#ifndef IMU_H
#define IMU_H

#include "Arduino.h"
#include "MPU9250.h"

void init_mpu();

void print_roll_pitch_yaw();
void print_quat();
#endif