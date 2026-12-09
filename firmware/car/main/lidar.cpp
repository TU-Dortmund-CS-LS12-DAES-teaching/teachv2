#include "lidar.h"

#include <Wire.h>
#include "vl53l0x-arduino/VL53L0X.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "drive.h"

#define MAX_LIDAR_ANGLE 90
#define CH_LIDAR LEDC_CHANNEL_2

static const gpio_num_t lidar_power_pins[NUMBER_OF_LIDARS] = {GPIO_NUM_0, GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_10};
static const uint8_t sensor_addresses[NUMBER_OF_LIDARS] = {0x30, 0x31, 0x32, 0x33, 0x34};

static VL53L0X sensors[NUMBER_OF_LIDARS];
static bool lidar_ready = false;
// Only the sensor task uses these after the setup
static double lidar_distances[NUMBER_OF_LIDARS];
static uint32_t lidar_updated_ms[NUMBER_OF_LIDARS];
static uint32_t lidar_echo_ms[NUMBER_OF_LIDARS];
static bool lidar_echo[NUMBER_OF_LIDARS];
static double lidar_angle = 0;

static void set_lidar_angle(double angle);

static float lidar_servo_us(double angle){
    return 1500 + angle * 2000 / 180;
}

static bool init_lidar_sensors(){
    for (int i = 0; i < NUMBER_OF_LIDARS; i++){
        gpio_set_direction(lidar_power_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(lidar_power_pins[i], 0);
    }

    for (int i = 0; i < NUMBER_OF_LIDARS; i++){
        gpio_set_level(lidar_power_pins[i], 1);
        vTaskDelay(10 / portTICK_PERIOD_MS);

        printf("Initializing LIDAR %d...\n", i + 1);
        sensors[i].setTimeout(500);
        if (!sensors[i].init()){
            printf("Failed to detect and initialize LIDAR %d\n", i + 1);
            return false;
        }
        sensors[i].setAddress(sensor_addresses[i]);
        if (!sensors[i].setMeasurementTimingBudget(33000)){
            printf("Failed to configure LIDAR %d\n", i + 1);
        }
        sensors[i].startContinuous();
        printf("LIDAR %d initialized with address 0x%X\n", i + 1, sensor_addresses[i]);
    }
    return true;
}

void init_lidar(){
    pwm_init_channel(CH_LIDAR, GPIO_NUM_19, lidar_servo_us(0));
    lidar_ready = init_lidar_sensors();

    set_lidar_angle(-MAX_LIDAR_ANGLE);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    set_lidar_angle(MAX_LIDAR_ANGLE);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    set_lidar_angle(0);
}

static uint32_t now_ms(){
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static void read_lidar(int i){
    VL53L0X *s = &sensors[i];
    uint8_t ready = s->readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
    if (s->last_status != 0 || !(ready & 0x07)) return;

    uint8_t status = (s->readReg(VL53L0X::RESULT_RANGE_STATUS) >> 3) & 0x0F;
    uint16_t mm = s->readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    s->writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    if (s->last_status != 0) return;

    bool measured = status == 11 && mm >= 30 && mm <= LIDAR_MAX_MM;
    bool no_echo = mm >= 8190 || (status == 11 && mm > LIDAR_MAX_MM);
    if (!measured && !no_echo) return;

    uint32_t now = now_ms();
    if (measured){
        lidar_distances[i] = mm;
        lidar_echo_ms[i] = now;
        lidar_echo[i] = true;
    }
    else {
        lidar_echo[i] = lidar_echo_ms[i] != 0 && now - lidar_echo_ms[i] <= LIDAR_ECHO_HOLD_MS;
        if (!lidar_echo[i]) lidar_distances[i] = LIDAR_MAX_MM;
    }
    lidar_updated_ms[i] = now;
}

bool lidars_fresh(const struct sensor_sample *sample, uint32_t max_age_ms){
    return now_ms() - sample->lidar_oldest_ms <= max_age_ms;
}

void lidar_update(){
    if (!lidar_ready) return;
    for (int i = 0; i < NUMBER_OF_LIDARS; i++) read_lidar(i);
}

void lidar_fill(struct sensor_sample *sample){
    sample->lidar_oldest_ms = lidar_updated_ms[0];
    for (int i = 0; i < NUMBER_OF_LIDARS; i++){
        sample->data.lidar_distances[i] = lidar_distances[i];
        sample->lidar_echo[i] = lidar_echo[i];
        if (lidar_updated_ms[i] < sample->lidar_oldest_ms) sample->lidar_oldest_ms = lidar_updated_ms[i];
    }
    sample->data.lidar_angle = lidar_angle;
}

static void set_lidar_angle(double angle){
    if (angle > MAX_LIDAR_ANGLE) angle = MAX_LIDAR_ANGLE;
    if (angle < -MAX_LIDAR_ANGLE) angle = -MAX_LIDAR_ANGLE;

    lidar_angle = angle;
    pwm_write_us(CH_LIDAR, lidar_servo_us(angle));
}
