#include "race.h"

#include "../sensor.h"
#include "../drive.h"
#include "../light.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// Without a new sample for this long the car is stopped
#define SAMPLE_TIMEOUT_MS 100

enum race_mode{
    INIT,
    RACING,
    FINISHED
};

// The obstacle stop of the drive task is off (freedom), as the race has no
// obstacle handling.
static void drive(double speed, double angle){
    send_drive_command(speed, angle, true);
}

void race_task(void *pvParameters){
    QueueHandle_t samples = (QueueHandle_t) pvParameters;
    enum race_mode mode=INIT;
    TickType_t mode_start = xTaskGetTickCount();

    double init_z_rotation=0;
    double init_y_position=0;
    double angle=0;

    while(1){
        // Every new sample starts one control step, so the sensor task sets the rate
        struct sensor_sample sample;
        if (xQueueReceive(samples, &sample, pdMS_TO_TICKS(SAMPLE_TIMEOUT_MS)) != pdPASS){
            drive(0, 0);
            continue;
        }
        const struct sensor_data &data = sample.data;
        uint32_t mode_ms = pdTICKS_TO_MS(xTaskGetTickCount() - mode_start);

        if(mode == INIT){
            drive(0, 0);
            if (mode_ms < RACE_INIT_MS){
                set_position_light(-45 + 90.0 * mode_ms / RACE_INIT_MS);
            }
            else{
                set_position_light(45);
                mode = RACING;
                mode_start = xTaskGetTickCount();
                init_z_rotation = data.ang_Z;
                init_y_position = data.int_pos_Y;
            }
        }
        else if(mode == RACING){
            if (mode_ms > RACE_DURATION_MS){
                mode = FINISHED;
                mode_start = xTaskGetTickCount();
            }

            //get current y position
            double current_y_position = data.int_pos_Y;
            //compute offset in y position from start
            double y_offset = current_y_position - init_y_position;
            printf("Y offset: %.2f\n", y_offset);
            //set the target z rotation (scale up with the offset from 0 to 5 or -5 degrees)
            double y_turn_scaling_factor=-5;
            double target_z_rotation = y_offset * y_turn_scaling_factor;
            if (target_z_rotation > 5) target_z_rotation = 5;
            if (target_z_rotation < -5) target_z_rotation = -5;

            double z_rotation = data.ang_Z - init_z_rotation;
            printf("Z rotation: %.2f\n", z_rotation);

            //relate z rotation to target
            z_rotation = z_rotation - target_z_rotation;

            double abs_z_rotation = z_rotation > 0 ? z_rotation : -z_rotation;
            double speed_discount_factor=abs_z_rotation / 10;
            if (speed_discount_factor >= 1) speed_discount_factor = 0.99;
            if (speed_discount_factor <= 0) speed_discount_factor = 0;
            double car_speed=RACE_MAX_SPEED * (1 - speed_discount_factor);

            angle = z_rotation;
            drive(car_speed, angle);
        }
        else if (mode == FINISHED){
            if (mode_ms < RACE_BRAKE_MS){
                drive(0, angle);  // the ESC drag brake stops the car
            }
            else{
                drive(0, 0);
                set_position_light(0);
            }
        }
    }
}
