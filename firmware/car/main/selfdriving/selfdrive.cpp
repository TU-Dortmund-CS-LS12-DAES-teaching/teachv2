#include "selfdrive.h"

#include <math.h>

#include "../sensor.h"
#include "../lidar.h"
#include "../drive.h"
#include "../light.h"

#define MAX_SPEED 5
#define TURN_SPEED 2
// Backing up from an obstacle: same gas as TURN_SPEED, full reverse was too fast
#define REVERSE_SPEED -2

#define SLOWDOWN_THRESHOLD 2000
#define STOP_THRESHOLD 300
#define BACKWARD_THRESHOLD 700
#define BACKWARD_DURATION_MS 2000
#define TURN_DURATION_MS 2000

#define MAX_STEER 45
#define STEER_GAIN 1.5
#define MIN_STEER_WEIGHT 0.3
#define LIDAR_MAX_AGE_MS 150
#define UNKNOWN_MM 1000
#define FREE_NEIGHBOR_MM 1500

enum { LEFT, FRONT_LEFT, FRONT, FRONT_RIGHT, RIGHT };

enum selfdrive_mode{
    FORWARD,
    BACKWARD,
    TURNING
};

static double clamp(double value, double low, double high){
    return value < low ? low : value > high ? high : value;
}

static double steering_distance(const struct sensor_sample *sample, int i){
    const double *d = sample->data.lidar_distances;
    if (sample->lidar_echo[i]) return d[i];

    double near = LIDAR_MAX_MM;
    for (int j = i - 1; j <= i + 1; j += 2){
        if (j >= 0 && j < NUMBER_OF_LIDARS && sample->lidar_echo[j]) near = fmin(near, d[j]);
    }
    return near >= FREE_NEIGHBOR_MM ? LIDAR_MAX_MM : fmin(near, UNKNOWN_MM);
}

// The obstacle stop of the drive task is off (freedom): this controller handles
// obstacles itself and has to drive close to them while turning.
static void drive(double speed, double angle){
    send_drive_command(speed, angle, true);
}

// pvParameters: queue with the sensor samples (see sensor_subscribe())
void self_driving_task(void *pvParameters){
    QueueHandle_t samples = (QueueHandle_t) pvParameters;
    enum selfdrive_mode mode=FORWARD;
    double turn_angle=0;
    TickType_t mode_start = xTaskGetTickCount();
    uint32_t iteration=0;

    while (1){
        // Every new sample starts one control step, so the sensor task sets the rate
        struct sensor_sample sample;
        bool received = xQueueReceive(samples, &sample, pdMS_TO_TICKS(LIDAR_MAX_AGE_MS)) == pdPASS;
        if (!received || !lidars_fresh(&sample, LIDAR_MAX_AGE_MS)){
            drive(0, 0);
            continue;
        }
        uint32_t mode_ms = pdTICKS_TO_MS(xTaskGetTickCount() - mode_start);

        const double *d = sample.data.lidar_distances;
        double s[NUMBER_OF_LIDARS];
        for (int i = 0; i < NUMBER_OF_LIDARS; i++) s[i] = steering_distance(&sample, i);

        double min_lidar = d[0];
        for (int i = 1; i < NUMBER_OF_LIDARS; i++){
            if (d[i] < min_lidar) min_lidar = d[i];
        }

        if (++iteration % 25 == 0){
            printf("mode=%d min=%.0f mm=[%.0f %.0f %.0f %.0f %.0f] steer=[%.0f %.0f %.0f %.0f %.0f]\n",
                   mode, min_lidar, d[0], d[1], d[2], d[3], d[4], s[0], s[1], s[2], s[3], s[4]);
        }

        if (mode == FORWARD){
            if (min_lidar <= STOP_THRESHOLD){
                drive(0, 0);

                int best = LEFT;
                for (int i = FRONT_LEFT; i <= RIGHT; i++){
                    if (i != FRONT && s[i] > s[best]) best = i;
                }
                turn_angle = (best - FRONT) * MAX_STEER / 2.0;
                set_position_light(turn_angle);

                mode = BACKWARD;
                mode_start = xTaskGetTickCount();
                continue;
            }

            double left = s[FRONT_LEFT] + 0.5 * s[LEFT];
            double right = s[FRONT_RIGHT] + 0.5 * s[RIGHT];
            double balance = (right - left) / (right + left);
            double closeness = clamp((SLOWDOWN_THRESHOLD - min_lidar) / (SLOWDOWN_THRESHOLD - STOP_THRESHOLD), 0, 1);

            double angle = MAX_STEER * clamp(STEER_GAIN * balance, -1, 1) * fmax(closeness, MIN_STEER_WEIGHT);
            double speed = fmax(MAX_SPEED * (1 - closeness), TURN_SPEED);

            drive(speed, angle);
            set_position_light(angle);
        }
        else if (mode == BACKWARD){
            drive(REVERSE_SPEED, 0);
            if (min_lidar > BACKWARD_THRESHOLD || mode_ms > BACKWARD_DURATION_MS){
                mode = TURNING;
                mode_start = xTaskGetTickCount();
            }
        }
        else if (mode == TURNING){
            drive(TURN_SPEED, turn_angle);
            if (mode_ms > TURN_DURATION_MS || min_lidar <= STOP_THRESHOLD){
                mode = FORWARD;
                mode_start = xTaskGetTickCount();
            }
        }
    }
}
