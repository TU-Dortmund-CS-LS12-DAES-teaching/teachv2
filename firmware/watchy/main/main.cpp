// Watchy rover controller firmware
//
// Tasks:
//   accel_task  (prio 4) - reads accelerometer, sends drive commands via ESP-NOW
//   map_task    (prio 3) - renders car + obstacles on the e-paper display
//
// Data between the tasks, the button ISR and the ESP-NOW receive callback goes
// through queues of length 1 that hold the newest value:
//   control_queue (main.cpp)   - button ISR -> accel_task, map_task
//   scan_queue    (sensor.cpp) - receive callback -> map_task
//
// Buttons: Top-Right = start/stop driving, Bottom-Right = freedom mode, Top-Left = reboot

#include <Arduino.h>
#include <Display.h>
#include <Fonts/FreeMonoBold18pt7b.h>
#include <GxEPD2_BW.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <string.h>

#include "config.h"
#include "helper.h"
#include "interface.h"
#include "nvs_flash.h"
#include "sensor.h"

GxEPD2_BW<WatchyDisplay, WatchyDisplay::HEIGHT> display{WatchyDisplay()};
GFXcanvas1 frame(WatchyDisplay::WIDTH, WatchyDisplay::HEIGHT);  // drawn first, then copied to the display

BMA423 sensor;  // accelerometer (configured in helper.h)

uint8_t rover_mac[] = CAR_MAC;  // MAC of the car this watch controls

// Set by the buttons. The button ISR owns the state and publishes every change.
struct control_state {
    bool motor_on;  // true while driving is active
    bool freedom;   // true: the car does not stop at obstacles
};

// Length 1: written with xQueueOverwriteFromISR, read with xQueuePeek
static QueueHandle_t control_queue;

// Newest control state. Before the first button press: parked, no freedom.
static struct control_state get_control_state() {
    struct control_state control = {};
    xQueuePeek(control_queue, &control, 0);
    return control;
}

// Draws the latest LiDAR scan: dots for echoes, lines between neighbouring echoes
void draw_radar() {
    const int c = RADAR_CENTER_PX;
    const float px_per_mm = (float)RADAR_RADIUS_PX / LIDAR_MAX_MM;

    for (int deg = 0; deg < 360; deg += 6) {
        float a = deg * M_PI / 180.0f;
        frame.drawPixel(c + RADAR_RING_MM * px_per_mm * sinf(a), c - RADAR_RING_MM * px_per_mm * cosf(a), GxEPD_BLACK);
    }

    frame.fillTriangle(c, c - CAR_TRIANGLE_SIZE, c - CAR_TRIANGLE_SIZE, c + CAR_TRIANGLE_SIZE,
                       c + CAR_TRIANGLE_SIZE, c + CAR_TRIANGLE_SIZE, GxEPD_BLACK);

    struct sensor_data scan;
    if (!get_latest_scan(&scan)) return;

    // Obstacle stop on the car: bar in front of the car and '!' top left
    if (scan.obstacle_stop) {
        frame.fillRect(c - 3 * CAR_TRIANGLE_SIZE, c - 3 * CAR_TRIANGLE_SIZE, 6 * CAR_TRIANGLE_SIZE + 1, 3, GxEPD_BLACK);
        frame.drawChar(2, 30, '!', GxEPD_BLACK, GxEPD_WHITE, 1);
    }

    int px[NUMBER_OF_LIDARS], py[NUMBER_OF_LIDARS];
    bool echo[NUMBER_OF_LIDARS];
    for (int i = 0; i < NUMBER_OF_LIDARS; i++) {
        double mm = scan.lidar_distances[i];
        echo[i] = mm > 0 && mm < LIDAR_MAX_MM;
        double a = ((i - NUMBER_OF_LIDARS / 2) * LIDAR_ANGLE_STEP + scan.lidar_angle) * M_PI / 180.0;
        double r = fmax(mm * px_per_mm, CAR_TRIANGLE_SIZE + OBSTACLE_DOT_RADIUS + 2);
        px[i] = c + r * sin(a);
        py[i] = c - r * cos(a);
        if (echo[i]) frame.fillCircle(px[i], py[i], OBSTACLE_DOT_RADIUS, GxEPD_BLACK);
        if (echo[i] && i > 0 && echo[i - 1]) {
            double ratio = fmax(mm, scan.lidar_distances[i - 1]) / fmin(mm, scan.lidar_distances[i - 1]);
            if (ratio <= WALL_LINK_RATIO) frame.drawLine(px[i - 1], py[i - 1], px[i], py[i], GxEPD_BLACK);
        }
    }
}

// Configure GPIO pins and show the startup screen
void initDisplay() {
    pinMode(DISPLAY_CS, OUTPUT);
    pinMode(DISPLAY_RES, OUTPUT);
    pinMode(DISPLAY_DC, OUTPUT);
    pinMode(DISPLAY_BUSY, OUTPUT);
    pinMode(BTN_BOTTOM_LEFT, INPUT);
    pinMode(BTN_BOTTOM_RIGHT, INPUT);
    pinMode(BTN_TOP_LEFT, INPUT);
    pinMode(BTN_TOP_RIGHT, INPUT);

    display.epd2.selectSPI(SPI, SPISettings(20000000, MSBFIRST, SPI_MODE0));
    display.epd2.setBusyCallback(nullptr); // Keep ESP-NOW active during display updates.
    display.init(0, true, 10, true);
    display.setFullWindow();
    display.fillScreen(GxEPD_WHITE);
    display.setTextColor(GxEPD_BLACK);
    display.setFont(&FreeMonoBold18pt7b);
    frame.setFont(&FreeMonoBold18pt7b);
    // display.setCursor(0, 75);
    // display.print("Press\nTop Right\nto Start!");
    display.display(false);
}

// Show 'D' (driving) or 'P' (parked) in the top-right corner
void draw_motor(const struct control_state& control) {
    frame.drawChar(180, 30, control.motor_on ? 'D' : 'P', GxEPD_BLACK, GxEPD_WHITE, 1);
    if (control.freedom) frame.drawChar(180, 195, 'F', GxEPD_BLACK, GxEPD_WHITE, 1);
}

// Print the frame as ASCII, one character per 2x4 pixel block
void print_frame() {
    char line[WatchyDisplay::WIDTH / 2 + 1];
    printf("FRAME_BEGIN\n");
    for (int y = 0; y < WatchyDisplay::HEIGHT; y += 4) {
        for (int x = 0; x < WatchyDisplay::WIDTH; x += 2) {
            bool black = false;
            for (int dy = 0; dy < 4; dy++)
                for (int dx = 0; dx < 2; dx++)
                    black |= !frame.getPixel(x + dx, y + dy);
            line[x / 2] = black ? '#' : '.';
        }
        line[WatchyDisplay::WIDTH / 2] = 0;
        printf("%s\n", line);
    }
    printf("FRAME_END\n");
}

// Init WiFi in station mode (required before ESP-NOW)
static void wifi_init() {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

// Print this watch's MAC to the serial console (useful for pairing)
static void print_mac() {
    uint8_t mac[6];
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK)
        printf("%02x:%02x:%02x:%02x:%02x:%02x\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    else
        printf("Failed to read MAC address\n");
}

// Receive callback: validate packet size and magic, then store the scan
void on_data_recv(const esp_now_recv_info_t* info, const uint8_t* incomingData, int len) {
    if (incomingData == nullptr || len != static_cast<int>(sizeof(struct sensor_data))) {
        return;
    }

    struct sensor_data data;
    memcpy(&data, incomingData, sizeof(data));
    if (data.magic != INTERFACE_MAGIC) {
        printf("Invalid magic number\n");
        return;
    }
    publish_scan(&data);
}

// Redraw the map every MAP_REFRESH_INTERVAL_MS
void map_task(void* pvParameters) {
    TickType_t lastWakeTime = xTaskGetTickCount();
    int partial_refresh_counter = 0;

    while (1) {
        frame.fillScreen(GxEPD_WHITE);
        draw_radar();
        draw_motor(get_control_state());

        static uint8_t last_frame[WatchyDisplay::WIDTH * WatchyDisplay::HEIGHT / 8];
        if (memcmp(last_frame, frame.getBuffer(), sizeof(last_frame)) == 0) {
            vTaskDelayUntil(&lastWakeTime, MAP_REFRESH_INTERVAL_MS / portTICK_PERIOD_MS);
            continue;
        }
        memcpy(last_frame, frame.getBuffer(), sizeof(last_frame));

        display.drawBitmap(0, 0, frame.getBuffer(), WatchyDisplay::WIDTH, WatchyDisplay::HEIGHT,
                           GxEPD_WHITE, GxEPD_BLACK);
        if (FRAME_DEBUG) print_frame();

        // E-paper needs occasional full refresh to avoid ghosting
        if (partial_refresh_counter < PARTIAL_REFRESH_LIMIT) {
            display.display(true);
            partial_refresh_counter++;
        } else {
            display.display(false);
            partial_refresh_counter = 0;
        }

        vTaskDelayUntil(&lastWakeTime, MAP_REFRESH_INTERVAL_MS / portTICK_PERIOD_MS);
    }
}

// Maps a raw tilt value to -limit..limit with a dead zone around level
// Maps a tilt angle in degrees to -limit..limit with a dead zone around level
static double tilt_to_command(double deg, double limit) {
    double magnitude = fmin(fabs(deg), TILT_FULL_DEG);
    if (magnitude <= TILT_DEAD_ZONE_DEG) return 0;
    double x = (magnitude - TILT_DEAD_ZONE_DEG) / (TILT_FULL_DEG - TILT_DEAD_ZONE_DEG);
    // Expo curve: gentle around level, still full output at TILT_FULL_DEG
    return copysign(((1 - TILT_EXPO) * x + TILT_EXPO * x * x * x) * limit, deg);
}

static double median3(const double v[3]) {
    return fmax(fmin(v[0], v[1]), fmin(fmax(v[0], v[1]), v[2]));
}

static void send_drive(double speed, double angle, bool freedom) {
    struct drive_data data = {INTERFACE_MAGIC, speed, angle, freedom};
    esp_err_t result = esp_now_send(rover_mac, (uint8_t*)&data, sizeof(data));
    if (CONTROL_DEBUG) printf("TX speed=%.2f angle=%.1f%s%s\n", speed, angle, freedom ? " F" : "", result == ESP_OK ? "" : " (send failed)");
}


// Read accelerometer tilt and send drive commands to the car
void accel_task(void* pvParameters) {
    _bmaConfig();
    bool was_on = false;
    bool armed = false;            // gas released after the watch was level once
    double hist_x[3], hist_y[3];   // last tilt angles; the median drops single sensor glitches
    int samples = 0;

    while (1) {
        struct control_state control = get_control_state();
        bool on = control.motor_on;
        if (on != was_on && CONTROL_DEBUG) printf("MODE %s\n", on ? "D" : "P");
        if (!on) {
            // Stop the car right away instead of waiting for its command timeout
            if (was_on)
                for (int i = 0; i < STOP_PACKETS; i++) send_drive(0, 0, control.freedom);
            was_on = false;
            vTaskDelay(ACCEL_TASK_INTERVAL_MS / portTICK_PERIOD_MS);
            continue;
        }
        if (!was_on) {
            samples = 0;
            armed = false;
        }
        was_on = true;

        // Tilt angles against the watch's vertical axis, independent per axis so
        // full gas and full steering can be held at the same time:
        //   -x = forward, x = backward, y = left, -y = right
        Accel acc;
        if (sensor.getAccel(acc)) {
            double g = sqrt((double)acc.x * acc.x + (double)acc.y * acc.y + (double)acc.z * acc.z);
            if (g <= ACCEL_MIN_G) {
                vTaskDelay(ACCEL_TASK_INTERVAL_MS / portTICK_PERIOD_MS);
                continue;
            }
            double up = fabs((double)acc.z);
            hist_x[samples % 3] = atan2(-(double)acc.x, up) * 180 / M_PI;
            hist_y[samples % 3] = atan2(-(double)acc.y, up) * 180 / M_PI;
            if (++samples < 3) {
                vTaskDelay(ACCEL_TASK_INTERVAL_MS / portTICK_PERIOD_MS);
                continue;
            }
            double tilt_x = median3(hist_x), tilt_y = median3(hist_y);
            // After switching to D, gas is released only once the watch was held level
            if (!armed && fabs(tilt_x) <= TILT_DEAD_ZONE_DEG) {
                armed = true;
                if (CONTROL_DEBUG) printf("ARMED\n");
            }
            send_drive(armed ? tilt_to_command(tilt_x, MAX_SPEED) : 0, tilt_to_command(tilt_y, MAX_ANGLE), control.freedom);
        }

        vTaskDelay(ACCEL_TASK_INTERVAL_MS / portTICK_PERIOD_MS);
    }
}

enum button { BUTTON_MOTOR, BUTTON_FREEDOM, BUTTON_COUNT };

// ISR: Top-Right button toggles driving on/off, Bottom-Right button toggles
// freedom mode (both debounced). Only this function changes the control state.
// The GPIO ISR service calls it for one button at a time.
static void on_button(void* arg) {
    static struct control_state control = {};
    static TickType_t last_press[BUTTON_COUNT] = {};
    int button = (int)(intptr_t)arg;

    TickType_t now = xTaskGetTickCountFromISR();
    if (now - last_press[button] < pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS)) return;
    last_press[button] = now;

    if (button == BUTTON_MOTOR) control.motor_on = !control.motor_on;
    else control.freedom = !control.freedom;
    xQueueOverwriteFromISR(control_queue, &control, NULL);
}

// ISR: Top-Left button reboots the watch
static void reset_watch(void* args) {
    abort();
}

// One-shot task: init peripherals, then spawn the two worker tasks
void setup(void* pvParameters) {
    initDisplay();

    sensor_init();

    ESP_ERROR_CHECK(nvs_flash_init());
    wifi_init();
    print_mac();
    ESP_ERROR_CHECK(esp_now_init());
    esp_now_register_recv_cb(on_data_recv);

    // Register the car as an ESP-NOW peer
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, rover_mac, 6);
    peerInfo.channel = ESPNOW_CHANNEL;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
        printf("Failed to add peer\n");

    xTaskCreate(accel_task, "accel_task", TASK_STACK_SIZE, NULL, PRIORITY_ACCEL, NULL);
    xTaskCreate(map_task, "map_task", TASK_STACK_SIZE, NULL, PRIORITY_MAP, NULL);

    vTaskDelete(NULL);
}

extern "C" void app_main() {
    // The button ISR writes into this queue, so it must exist first
    control_queue = xQueueCreate(1, sizeof(struct control_state));

    // Register button interrupts
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_set_intr_type((gpio_num_t)BTN_TOP_RIGHT, GPIO_INTR_NEGEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)BTN_TOP_RIGHT, on_button, (void*)BUTTON_MOTOR));
    ESP_ERROR_CHECK(gpio_set_intr_type((gpio_num_t)BTN_BOTTOM_RIGHT, GPIO_INTR_NEGEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)BTN_BOTTOM_RIGHT, on_button, (void*)BUTTON_FREEDOM));
    ESP_ERROR_CHECK(gpio_set_intr_type((gpio_num_t)BTN_TOP_LEFT, GPIO_INTR_NEGEDGE));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)BTN_TOP_LEFT, reset_watch, NULL));

    xTaskCreate(setup, "setup", TASK_STACK_SIZE, NULL, configMAX_PRIORITIES - 1, NULL);
}
