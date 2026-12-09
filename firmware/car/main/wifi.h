#pragma once

// pvParameters: queue with the sensor samples to send (see sensor_subscribe())
void send_task(void *pvParameters);

// remote_control: drive commands from the watch are passed to the drive task
void setup_wifi(bool remote_control);