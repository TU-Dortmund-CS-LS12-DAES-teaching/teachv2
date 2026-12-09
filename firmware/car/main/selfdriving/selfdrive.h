#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// pvParameters: queue with the sensor samples (see sensor_subscribe())
void self_driving_task(void *pvParameters);
