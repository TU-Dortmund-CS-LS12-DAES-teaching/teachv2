#pragma once

#include <stdint.h>
#include "interface.h"
#include "sensor.h"

#define LIDAR_ECHO_HOLD_MS 300

// init_lidar(), lidar_update() and lidar_fill() belong to the sensor task (and
// the setup before it starts). Other tasks get the values in a sensor_sample.
void init_lidar();
void lidar_update();
void lidar_fill(struct sensor_sample *sample);

// true if every lidar delivered a measurement within the last max_age_ms
bool lidars_fresh(const struct sensor_sample *sample, uint32_t max_age_ms);
