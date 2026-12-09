// Watchy-specific tunable constants
#pragma once

// MAC address of the rover car
#define CAR_MAC {0x7c, 0x2c, 0x67, 0x45, 0x40, 0xc0}

// ESP-NOW WiFi channel (must match the car)
#define ESPNOW_CHANNEL 7

// Maximum drive command values
#define MAX_SPEED 5
#define MAX_ANGLE 45

// Tilt angle (per axis) for full gas / full steering, and the level dead zone
#define TILT_FULL_DEG 55.0
#define TILT_DEAD_ZONE_DEG 6.0
// 0 = linear, 1 = fully cubic: less response near level, same maximum
#define TILT_EXPO 0.6

// Readings below this total acceleration (raw) are ignored as invalid
#define ACCEL_MIN_G 300

// Stop commands sent when switching from D to P
#define STOP_PACKETS 3
#define BUTTON_DEBOUNCE_MS 300

// Serial debug output: mode changes and every sent drive command
#define CONTROL_DEBUG 0
// Serial debug output: every display frame as ASCII (needs 921600 baud)
#define FRAME_DEBUG 0

// Radar: car in the display center, LIDAR_MAX_MM at RADAR_RADIUS_PX
#define RADAR_CENTER_PX     100
#define RADAR_RADIUS_PX     95
#define RADAR_RING_MM       1000
#define CAR_TRIANGLE_SIZE   5
#define OBSTACLE_DOT_RADIUS 3
#define SCAN_TIMEOUT_MS     1000
// Neighbouring echoes are joined only if their distances fit one straight wall
// (a wall facing both sensors gives a ratio of 1.41)
#define WALL_LINK_RATIO     1.6

// Full e-paper refresh every N partial refreshes (avoids ghosting)
#define PARTIAL_REFRESH_LIMIT 60

#define ACCEL_TASK_INTERVAL_MS   20
#define MAP_REFRESH_INTERVAL_MS 400

#define PRIORITY_ACCEL  4
#define PRIORITY_MAP    3
#define TASK_STACK_SIZE 4096
