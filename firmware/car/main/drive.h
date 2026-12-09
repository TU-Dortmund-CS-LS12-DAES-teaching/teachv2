#pragma once

#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"

#include "interface.h"

// Published by the drive task after every command
struct drive_state {
    double speed;              // gas applied to the ESC, after limits and SPEED_SCALE
    TickType_t obstacle_tick;  // time of the last obstacle stop, 0 = none so far
};

void init_drive();

void pwm_init_channel(ledc_channel_t channel, gpio_num_t pin, float us);
void pwm_write_us(ledc_channel_t channel, float us);

void drive_task(void *pvParameters);

// The only way to move the car. The drive task executes the newest command and
// stops the car when no command arrives for a while. Only one source may send:
// the ESP-NOW receive callback or one on-board controller (see DRIVE_MODE).
void send_drive_command(const struct drive_data *data);
void send_drive_command(double speed, double angle, bool freedom);

// Newest state of the drive task
struct drive_state get_drive_state();
bool obstacle_stop_active(const struct drive_state *state);
