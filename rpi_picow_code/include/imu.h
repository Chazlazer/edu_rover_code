#ifndef IMU_H
#define IMU_H

#include "Arduino.h"
#include "MPU9250.h"

bool init_mpu();   // false = IMU not found (non-blocking)

void print_roll_pitch_yaw();

#endif