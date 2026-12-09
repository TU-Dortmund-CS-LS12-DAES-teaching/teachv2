#pragma once

#include "neopixel.h"

#include "driver/gpio.h"

// 0 = no LEDs fitted: nothing is initialized and all light functions do nothing
// 1 = LED strip on NEOPIXEL_PIN
#define LIGHT_ENABLED 0

#define NEOPIXEL_PIN GPIO_NUM_20
#define PIXEL_COUNT 10

void init_light();

void set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
void update_pixels();


#define FIRST_POSITION_LIGHT_INDEX 0
#define LAST_POSITION_LIGHT_INDEX 9
#define POSITION_LIGHT_WIDTH 3
#define POSITION_LIGHT_CENTER_COLOR_R 255
#define POSITION_LIGHT_CENTER_COLOR_G 0
#define POSITION_LIGHT_CENTER_COLOR_B 0
#define POSITION_LIGHT_SIDE_COLOR_R 0
#define POSITION_LIGHT_SIDE_COLOR_G 0
#define POSITION_LIGHT_SIDE_COLOR_B 255
void set_position_light(double position);