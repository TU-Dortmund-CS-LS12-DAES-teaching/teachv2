// Keeps the newest sensor data received from the car via ESP-NOW.

#include "sensor.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "config.h"

struct scan_msg {
    struct sensor_data data;
    TickType_t ticks;  // time of reception
};

// Length 1: written with xQueueOverwrite, read with xQueuePeek
static QueueHandle_t scan_queue;

void sensor_init() {
    scan_queue = xQueueCreate(1, sizeof(struct scan_msg));
}

void publish_scan(const struct sensor_data* data) {
    struct scan_msg msg = {*data, xTaskGetTickCount()};
    xQueueOverwrite(scan_queue, &msg);
}

bool get_latest_scan(struct sensor_data* data) {
    struct scan_msg msg;
    if (xQueuePeek(scan_queue, &msg, 0) != pdPASS) return false;
    *data = msg.data;
    return xTaskGetTickCount() - msg.ticks <= pdMS_TO_TICKS(SCAN_TIMEOUT_MS);
}
