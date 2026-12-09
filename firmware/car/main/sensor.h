#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "interface.h"

// The sensor task is the only task with a fixed period. All tasks that wait for
// its samples run at this period or a multiple of it.
#define SENSOR_PERIOD_MS 20

// One complete measurement cycle of the sensor task. It is copied as a whole
// through the queues, so all values of a sample belong to the same cycle.
struct sensor_sample {
    struct sensor_data data;            // packet that is sent to the watch
    bool lidar_echo[NUMBER_OF_LIDARS];  // false: no echo, the distance is LIDAR_MAX_MM
    uint32_t lidar_oldest_ms;           // time of the oldest lidar measurement, see lidars_fresh()
};

void init_sensors(bool imu_enabled);

// Returns a queue of length 1 that gets every divider-th sample. A sample that
// was not read is replaced by the next one. xQueueReceive waits for a new
// sample, xQueuePeek reads the newest one without removing it.
// Must be called before start_sensor_task().
QueueHandle_t sensor_subscribe(uint32_t divider);

void start_sensor_task();
