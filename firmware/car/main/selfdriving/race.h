#pragma once

#define RACE_MAX_SPEED 50
// Light sweep before the start
#define RACE_INIT_MS 900
#define RACE_DURATION_MS 2000
// The steering angle is held this long after the finish while the car brakes
#define RACE_BRAKE_MS 1000

// pvParameters: queue with the sensor samples (see sensor_subscribe())
void race_task(void *pvParameters);
