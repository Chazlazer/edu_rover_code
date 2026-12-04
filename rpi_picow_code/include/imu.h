#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

// MPU9250 / MPU6500 accelerometer + gyro on Wire1 (control core only).
//
// Frame (ROS REP 103): x forward, y left, z up. Angles in radians,
// counter-clockwise positive:
//   roll  + = right side down (rotation about x)
//   pitch + = nose DOWN       (rotation about y, which points left)
//   yaw   + = turned left     (rotation about z)
// The chip's mounting is set with IMU_AXIS_FORWARD / IMU_AXIS_LEFT.
//
// A new sample is read when the chip's data-ready interrupt (IMU_INT_PIN)
// goes high, 200 times a second. Attitude comes from a Mahony filter
// (gyro + accelerometer, no magnetometer: it's unreliable next to motors),
// so roll/pitch are absolute but yaw is integrated gyro and drifts slowly.
// The gyro bias is measured while the rover sits still after power-up and
// kept up to date whenever the rover is stationary.

struct ImuState
{
    bool ok;            // chip found and configured
    bool calibrated;    // gyro bias measured (yaw is meaningful)
    bool int_seen;      // data-ready interrupt has been seen on IMU_INT_PIN
    uint32_t samples;

    float roll, pitch, yaw;   // rad
    float wx, wy, wz;         // body rates, rad/s (bias removed)
    float ax, ay, az;         // specific force, m/s^2 (reads +9.8 on z when level)
    float qw, qx, qy, qz;     // orientation quaternion (world z up)
};

// Configure the chip. Call in setup1() after init_i2c_bus().
// Returns false if no MPU9250/MPU6500 answers.
bool imu_init();

// Call every control loop. stationary = rover commanded still and wheels
// stopped (used to keep the gyro bias up to date). Returns true when a new
// sample was processed.
bool imu_update(bool stationary);

const ImuState &imu_state();

uint8_t imu_who_am_i();   // chip ID read at init (0x71 MPU9250, 0x70 MPU6500, 0x73 MPU9255)

#endif
