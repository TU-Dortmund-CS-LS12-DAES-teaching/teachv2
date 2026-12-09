#include "drive.h"

#include <math.h>
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "interface.h"
#include "lidar.h"
#include "sensor.h"

#define MAX_GAS 5
#define MAX_ANGLE 45

#define PWM_PERIOD_US 20000.0f
#define PWM_STEPS (1 << 14)
#define NEUTRAL_US (76.0f * PWM_PERIOD_US / 1024)
#define LEFT_US (51.0f * PWM_PERIOD_US / 1024)
#define RIGHT_US (102.0f * PWM_PERIOD_US / 1024)

// ESC: Hobbywing QuicRun WP 10BL60 G2, running mode "Forward with reverse"
// ESC pulse offset from neutral where the motor starts, and per gas unit
#define ESC_START_US 49.0f
#define ESC_US_PER_GAS (2000.0f / 180)
// Scales every gas command (Watchy, self-driving, race) before the ESC mapping
#define SPEED_SCALE 0.5
// The ESC reacts more strongly per microsecond in reverse; tuned by feel
#define REVERSE_GAIN 0.5
// Commands below this (before SPEED_SCALE) count as 0, so wobbling around level
// does not twitch the motor
#define MIN_GAS 0.3

// Obstacle stop (off in freedom mode): forward gas is cut when an echo lies in
// the corridor along the steering direction closer than the stop distance.
// The drag brake of the ESC (set to 40 %) then stops the car.
#define STOP_MIN_MM 250
#define STOP_MM_PER_GAS 100
#define CORRIDOR_HALF_MM 200
#define LIDAR_MAX_AGE_MS 150
// Keeps the obstacle flag set a bit longer so the watch display does not flicker
#define OBSTACLE_HOLD_MS 500

// The car stops when no drive command arrives for this long
#define COMMAND_TIMEOUT_MS 600

// Steering speed in degrees per second
#define STEER_RATE 240.0f
#define STEER_RETURN_RATE 360.0f
// Time between two servo updates while the steering is moving
#define STEER_STEP_MS 10

#define CH_ESC LEDC_CHANNEL_0
#define CH_STEER LEDC_CHANNEL_1

// All data between tasks goes through these queues. Each has length 1 and is
// written with xQueueOverwrite, so it always holds the newest value.
static QueueHandle_t drive_queue;  // struct drive_data: command for the drive task
static QueueHandle_t steer_queue;  // float: steering target in degrees for the steer task
static QueueHandle_t state_queue;  // struct drive_state: read with xQueuePeek
static QueueHandle_t scan_queue;   // struct sensor_sample: newest sample, read with xQueuePeek

static void steer_task(void *pvParameters);
static double set_speed(double speed);
static void set_angle(double angle);

static uint32_t duty(float us){
    return lroundf(us * PWM_STEPS / PWM_PERIOD_US);
}

void pwm_write_us(ledc_channel_t ch, float us){
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty(us));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void pwm_init_channel(ledc_channel_t channel, gpio_num_t pin, float us){
    ledc_channel_config_t ch = {};
    ch.gpio_num = pin;
    ch.speed_mode = LEDC_LOW_SPEED_MODE;
    ch.channel = channel;
    ch.timer_sel = LEDC_TIMER_0;
    ch.duty = duty(us);
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

static void init_pwm(){
    ledc_timer_config_t timer = {};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_14_BIT;
    timer.timer_num = LEDC_TIMER_0;
    timer.freq_hz = 50;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    pwm_init_channel(CH_ESC, GPIO_NUM_11, NEUTRAL_US);
    pwm_init_channel(CH_STEER, GPIO_NUM_18, NEUTRAL_US);
}

void init_drive(){
    drive_queue = xQueueCreate(1, sizeof(struct drive_data));
    steer_queue = xQueueCreate(1, sizeof(float));
    state_queue = xQueueCreate(1, sizeof(struct drive_state));
    scan_queue = sensor_subscribe(1);

    struct drive_state state = {};
    xQueueOverwrite(state_queue, &state);

    printf("Setting up servos...\n");
    init_pwm();
    xTaskCreate(steer_task, "Steer Task", 2048, NULL, 6, NULL);

    set_speed(0);
    set_angle(MAX_ANGLE);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    set_angle(-MAX_ANGLE);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    set_angle(0);
}

void send_drive_command(const struct drive_data *data){
    xQueueOverwrite(drive_queue, data);
}

void send_drive_command(double speed, double angle, bool freedom){
    struct drive_data data = {INTERFACE_MAGIC, speed, angle, freedom};
    send_drive_command(&data);
}

struct drive_state get_drive_state(){
    struct drive_state state = {};
    xQueuePeek(state_queue, &state, 0);
    return state;
}

bool obstacle_stop_active(const struct drive_state *state){
    return state->obstacle_tick != 0 && xTaskGetTickCount() - state->obstacle_tick < pdMS_TO_TICKS(OBSTACLE_HOLD_MS);
}

static bool path_blocked(double speed, double angle){
    struct sensor_sample scan;
    if (xQueuePeek(scan_queue, &scan, 0) != pdPASS) return false;
    if (!lidars_fresh(&scan, LIDAR_MAX_AGE_MS)) return false;
    double stop_mm = STOP_MIN_MM + fmin(speed, MAX_GAS) * STOP_MM_PER_GAS;
    for (int i = 0; i < NUMBER_OF_LIDARS; i++){
        if (!scan.lidar_echo[i]) continue;
        double rel = ((i - NUMBER_OF_LIDARS / 2) * LIDAR_ANGLE_STEP + scan.data.lidar_angle - angle) * M_PI / 180;
        double d = scan.data.lidar_distances[i];
        double along = d * cos(rel), side = fabs(d * sin(rel));
        if (along > 0 && along < stop_mm && side < CORRIDOR_HALF_MM) return true;
    }
    return false;
}

void drive_task(void *pvParameters){
    struct drive_state state = {};
    while(1){
        //wait for next queue item
        struct drive_data data;
        if (xQueueReceive(drive_queue, &data, pdMS_TO_TICKS(COMMAND_TIMEOUT_MS)) != pdPASS){
            //timeout, stop the car
            data = {};
        }
        else if (!data.freedom && data.speed > 0 && path_blocked(data.speed, data.angle)){
            data.speed = 0;
            state.obstacle_tick = xTaskGetTickCount();
        }
        state.speed = set_speed(data.speed);
        set_angle(data.angle);
        xQueueOverwrite(state_queue, &state);
    }
}

// Returns the gas that was applied
static double set_speed(double speed){
    if (speed > MAX_GAS) speed = MAX_GAS;
    if (speed < -MAX_GAS) speed = -MAX_GAS;
    if (fabs(speed) < MIN_GAS) speed = 0;
    speed *= SPEED_SCALE;

    // ESC runs in "Forward and Reverse" mode: same start threshold in both
    // directions, the gas part above it is scaled by REVERSE_GAIN in reverse
    float out_us = NEUTRAL_US;
    if (speed > 0) out_us += ESC_START_US + speed * ESC_US_PER_GAS;
    if (speed < 0) out_us -= ESC_START_US - speed * REVERSE_GAIN * ESC_US_PER_GAS;
    pwm_write_us(CH_ESC, out_us);
    return speed;
}

static void set_angle(double angle){
    if (angle > MAX_ANGLE) angle = MAX_ANGLE;
    if (angle < -MAX_ANGLE) angle = -MAX_ANGLE;

    float target = angle;
    xQueueOverwrite(steer_queue, &target);
}

// Moves the servo towards the target at a limited rate
static void steer_task(void *pvParameters){
    float target = 0, current = 0, written = NAN;
    TickType_t last_step = xTaskGetTickCount();
    while(1){
        // At the target the task sleeps until a new target arrives. While the
        // servo is moving, the receive timeout sets the time between two steps.
        bool moving = current != target;
        xQueueReceive(steer_queue, &target, moving ? pdMS_TO_TICKS(STEER_STEP_MS) : portMAX_DELAY);

        // A new target can end the wait early, so the step uses the measured time
        TickType_t now = xTaskGetTickCount();
        float dt = moving ? pdTICKS_TO_MS(now - last_step) / 1000.0f : 0;
        last_step = now;

        bool returning = target * current < 0 || fabsf(target) < fabsf(current);
        float step = (returning ? STEER_RETURN_RATE : STEER_RATE) * dt;
        float diff = target - current;
        current = fabsf(diff) <= step ? target : current + copysignf(step, diff);

        if (current != written){
            float span = current < 0 ? NEUTRAL_US - LEFT_US : RIGHT_US - NEUTRAL_US;
            pwm_write_us(CH_STEER, NEUTRAL_US + current * span / MAX_ANGLE);
            written = current;
        }
    }
}
