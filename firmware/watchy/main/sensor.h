// Sensor data from the car: the newest scan is kept in a queue of length 1
#pragma once

#include "interface.h"

void sensor_init();

// Stores a scan as the newest one. Called from the ESP-NOW receive callback,
// which runs in the WiFi task.
void publish_scan(const struct sensor_data* data);

// Copies the latest scan; false if none arrived within SCAN_TIMEOUT_MS
bool get_latest_scan(struct sensor_data* data);
