#pragma once

#include "interface.h"

void init_imu();
// car_speed: gas currently applied by the drive task, used for the position estimate
void imu_update(double dt, double car_speed);
void imu_fill(struct sensor_data *data);
