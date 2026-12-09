#include "sensor.h"

#include <assert.h>
#include <Wire.h>
#include "freertos/task.h"

#include "lidar.h"
#include "imu.h"
#include "drive.h"

#define MAX_SUBSCRIBERS 4

struct subscriber {
    QueueHandle_t queue;
    uint32_t divider;
};

// Filled by sensor_subscribe() before the sensor task exists. The task only reads it.
static struct subscriber subscribers[MAX_SUBSCRIBERS];
static int subscriber_count = 0;
static bool task_started = false;

void init_sensors(bool imu_enabled){
    Wire.setPins(6, 7);
    Wire.begin();
    Wire.setClock(400000);

    init_lidar();
    if (imu_enabled) init_imu();

    printf("All sensors initialized!\n");
}

QueueHandle_t sensor_subscribe(uint32_t divider){
    assert(!task_started && subscriber_count < MAX_SUBSCRIBERS && divider > 0);
    QueueHandle_t queue = xQueueCreate(1, sizeof(struct sensor_sample));
    assert(queue);
    subscribers[subscriber_count++] = {queue, divider};
    return queue;
}

static void sensor_task(void *pvParameters){
    TickType_t last_wake_time = xTaskGetTickCount();
    for (uint32_t cycle = 0; ; cycle++){
        struct drive_state drive = get_drive_state();

        imu_update(SENSOR_PERIOD_MS / 1000.0, drive.speed);
        lidar_update();

        struct sensor_sample sample = {};
        sample.data.magic = INTERFACE_MAGIC;
        lidar_fill(&sample);
        imu_fill(&sample.data);
        sample.data.obstacle_stop = obstacle_stop_active(&drive);

        for (int i = 0; i < subscriber_count; i++){
            if (cycle % subscribers[i].divider == 0) xQueueOverwrite(subscribers[i].queue, &sample);
        }
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

void start_sensor_task(){
    task_started = true;
    xTaskCreate(sensor_task, "Sensor Task", 4096, NULL, 5, NULL);
}
