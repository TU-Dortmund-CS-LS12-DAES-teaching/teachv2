// 0 = IMU disabled, 1 = IMU enabled
#define IMU_ENABLED 0

// Source of the drive commands. Exactly one source is active, so commands from
// the watch and from an on-board controller cannot mix.
#define MODE_REMOTE 0     // Watchy via ESP-NOW
#define MODE_SELFDRIVE 1
#define MODE_RACE 2       // needs IMU_ENABLED 1
#define DRIVE_MODE MODE_SELFDRIVE // MODE_SELFDRIVE or MODE_REMOTE

#if DRIVE_MODE == MODE_RACE && !IMU_ENABLED
#error "MODE_RACE needs IMU_ENABLED 1: the race steers by the IMU heading"
#endif

// The watch gets every 5th sensor sample: 5 * SENSOR_PERIOD_MS = 100 ms
#define TELEMETRY_DIVIDER 5

#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"

#include "sensor.h"
#include "wifi.h"
#include "drive.h"
#include "light.h"
#include "selfdriving/selfdrive.h"
#include "selfdriving/race.h"

#include <string.h>
//include for esp_read_mac
#include "esp_mac.h"

extern "C" void app_main(void)
{
    printf("Initializing System\n");

    //get a unique hardware id: the 6-byte WiFi station MAC (same address the watch sends to).
    //esp_efuse_mac_get_default() must not be used here: on the ESP32-C6 it writes an
    //8-byte EUI-64 address.
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK){
        printf("Failed to read MAC address\n");
    }
    printf("Device MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    init_light();
    init_drive();
    init_sensors(IMU_ENABLED);
    //must run after init_drive(): the ESP-NOW receive callback writes into drive_queue
    setup_wifi(DRIVE_MODE == MODE_REMOTE);

    xTaskCreate(send_task, "Send Task", 4096, sensor_subscribe(TELEMETRY_DIVIDER), 5, NULL);
    xTaskCreate(drive_task, "Drive Task", 4096, NULL, 5, NULL);
#if DRIVE_MODE == MODE_SELFDRIVE
    xTaskCreate(self_driving_task, "Self Driving Task", 4096, sensor_subscribe(1), 5, NULL);
#elif DRIVE_MODE == MODE_RACE
    xTaskCreate(race_task, "Race Task", 4096, sensor_subscribe(1), 5, NULL);
#endif
    //last: all sensor_subscribe() calls must be done before the first sample is published
    start_sensor_task();


     /* Print chip information */
}
