#include "wifi.h"
#include "freertos/FreeRTOS.h"

#include "esp_now.h"
#include "esp_wifi.h"
#include "espnow_example.h"

#include "nvs_flash.h"

#include <string.h>
#include <cmath>

#include "interface.h"
#include "sensor.h"

#include "drive.h"

static void example_wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK( esp_wifi_init(&cfg) );
    ESP_ERROR_CHECK( esp_wifi_set_storage(WIFI_STORAGE_RAM) );
    ESP_ERROR_CHECK( esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK( esp_wifi_start());
    ESP_ERROR_CHECK( esp_wifi_set_channel(7, WIFI_SECOND_CHAN_NONE));

#if CONFIG_ESPNOW_ENABLE_LONG_RANGE
    ESP_ERROR_CHECK( esp_wifi_set_protocol(ESPNOW_WIFI_IF, WIFI_PROTOCOL_11B|WIFI_PROTOCOL_11G|WIFI_PROTOCOL_11N|WIFI_PROTOCOL_LR) );
#endif
}

// Single Watchy receiver
#define NUM_PAIRED_WATCHES 1
uint8_t paired_watch_addresses[NUM_PAIRED_WATCHES][6] = {
    {0x4c, 0x75, 0x25, 0xa7, 0x5a, 0x8c}
};


struct struct_message {
  double d;
} __attribute__((packed));

void OnDataSent(const wifi_tx_info_t* info, esp_now_send_status_t status) {
//   printf("Last Packet Send Status: ");
//   printf(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success\n" : "Delivery Fail\n");
}

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len){
    if (incomingData == nullptr || len != static_cast<int>(sizeof(struct drive_data))) {
        return;
    }

    struct drive_data data;
    memcpy(&data, incomingData, sizeof(data));
    if (data.magic != INTERFACE_MAGIC) {
        return;
    }
    // NaN passes the limits in the drive task and the steering would never reach its target
    if (!std::isfinite(data.speed) || !std::isfinite(data.angle)) {
        return;
    }

    send_drive_command(&data);
}


// Sends every sample it gets. The sensor task sets the rate.
void send_task(void *pvParameters){
    QueueHandle_t samples = (QueueHandle_t) pvParameters;
    while(1){
        struct sensor_sample sample;
        xQueueReceive(samples, &sample, portMAX_DELAY);

        for (int i = 0; i < NUM_PAIRED_WATCHES; i++) {
            esp_now_send(paired_watch_addresses[i], (uint8_t *) &sample.data, sizeof(struct sensor_data));
        }
    }
}

void setup_wifi(bool remote_control){
    //WIFI Stuff
    nvs_flash_init();
    example_wifi_init();
    printf("WiFi initialized\n");

    uint8_t baseMac[6];
    esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
    if (ret == ESP_OK) {
        printf("%02x:%02x:%02x:%02x:%02x:%02x\n",
                    baseMac[0], baseMac[1], baseMac[2],
                    baseMac[3], baseMac[4], baseMac[5]);
    }

    // Init ESP-NOW
    if (esp_now_init() != ESP_OK) {
        printf("Error initializing ESP-NOW");
    }


    esp_now_register_send_cb(OnDataSent);

    for (int i = 0; i < NUM_PAIRED_WATCHES; i++) {
        esp_now_peer_info_t peerInfo = {};
        memcpy(peerInfo.peer_addr, paired_watch_addresses[i], 6);
        peerInfo.channel = 7;
        peerInfo.encrypt = false;

        // Add peer        
        if (esp_now_add_peer(&peerInfo) != ESP_OK){
            printf("Failed to add peer %d\n", i);
        } else {
            printf("Peer %d added\n", i);
        }
    }

    if (remote_control) esp_now_register_recv_cb(OnDataRecv);

    //EOF WIFI Stuff
}
