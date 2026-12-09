#include "light.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

tNeopixelContext neopixel;

tNeopixel pixel[PIXEL_COUNT];

void light_test_sequence(){
    //all white on
    for (int i = 0; i < PIXEL_COUNT; i++){
        set_pixel(i, 255, 255, 255);
    }
    update_pixels();
    vTaskDelay(1000 / portTICK_PERIOD_MS);

    uint8_t round_rgb_color[3][3]={{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
    for (int i = 0; i < 3; i++){
        for (int j = 0; j < PIXEL_COUNT; j++){
            set_pixel(j, round_rgb_color[i][0], round_rgb_color[i][1], round_rgb_color[i][2]);
            //all other pixels off
            for (int k = 0; k < PIXEL_COUNT; k++){
                if (k != j){
                    set_pixel(k, 0, 0, 0);
                }
            }
            update_pixels();
            vTaskDelay(100 / portTICK_PERIOD_MS);
        }
    }
    //all white on
    for (int i = 0; i < PIXEL_COUNT; i++){
        set_pixel(i, 0, 255, 0);
    }
    update_pixels();
}

void init_light(){
    if (!LIGHT_ENABLED) return;

    neopixel=neopixel_Init(PIXEL_COUNT, NEOPIXEL_PIN);
    for (int i = 0; i < PIXEL_COUNT; i++){
        pixel[i].index = i;
        pixel[i].rgb = 0;
    }
    update_pixels();

    light_test_sequence();
}

void set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b){
    if (!LIGHT_ENABLED || index >= PIXEL_COUNT) return;

    pixel[index].rgb=NP_RGB(r, g, b);
}
void update_pixels(){
    if (!LIGHT_ENABLED) return;

    neopixel_SetPixel(neopixel, pixel, PIXEL_COUNT);
}

void set_position_light(double position){
    if (!LIGHT_ENABLED) return;

    int num_leds = LAST_POSITION_LIGHT_INDEX - FIRST_POSITION_LIGHT_INDEX + 1;
    double t = (position + 45.0) / 90.0;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    double float_center = FIRST_POSITION_LIGHT_INDEX + t * (num_leds - 1);
    double half_width = POSITION_LIGHT_WIDTH / 2.0;

    for (int i = FIRST_POSITION_LIGHT_INDEX; i <= LAST_POSITION_LIGHT_INDEX; i++) {
        double dist = (i >= float_center) ? (i - float_center) : (float_center - i);
        if (dist >= half_width) {
            set_pixel(i, 0, 0, 0);
            continue;
        }
        // brightness falls off linearly from 1 at center to 0 at half_width
        double brightness = 1.0 - dist / half_width;
        // color blends from center_color at dist=0 to side_color at dist=1
        double center_factor = (dist < 1.0) ? (1.0 - dist) : 0.0;
        double side_factor = 1.0 - center_factor;

        uint8_t r = (uint8_t)((POSITION_LIGHT_CENTER_COLOR_R * center_factor + POSITION_LIGHT_SIDE_COLOR_R * side_factor) * brightness);
        uint8_t g = (uint8_t)((POSITION_LIGHT_CENTER_COLOR_G * center_factor + POSITION_LIGHT_SIDE_COLOR_G * side_factor) * brightness);
        uint8_t b = (uint8_t)((POSITION_LIGHT_CENTER_COLOR_B * center_factor + POSITION_LIGHT_SIDE_COLOR_B * side_factor) * brightness);
        set_pixel(i, r, g, b);
    }
    update_pixels();
}