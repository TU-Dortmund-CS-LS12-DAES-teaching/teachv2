#pragma once

#include <cstdint>

#define INTERFACE_MAGIC UINT32_C(0xDEADBEEF)
#define NUMBER_OF_LIDARS 5
#define LIDAR_ANGLE_STEP 45.0 // Degrees between adjacent sensors
#define LIDAR_MAX_MM 2000 // Sent when a sensor has no echo

// ESP-NOW packets are copied as raw bytes. Both targets must use this layout.
struct sensor_data {
    uint32_t magic;
    double lidar_distances[NUMBER_OF_LIDARS];
    double pos_X;
    double pos_Y;
    double int_speed_X;
    double int_speed_Y;
    double int_pos_X;
    double int_pos_Y;
    double gyr_X;
    double gyr_Y;
    double gyr_Z;
    double ang_X;
    double ang_Y;
    double ang_Z;
    double lidar_angle; // Servo angle relative to the car, in degrees
    uint32_t obstacle_stop; // 1 = forward gas was recently cut by the obstacle stop
};

struct drive_data {
    uint32_t magic;
    double speed;
    double angle;
    uint32_t freedom; // 1 = no obstacle stop on the car
};
