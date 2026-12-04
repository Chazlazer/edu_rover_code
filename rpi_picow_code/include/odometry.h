#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <Arduino.h>

// Dead-reckoning: where the rover is relative to where odometry was last reset.
//
// Frames follow ROS (REP 103 / REP 105) so this can be published later as
// nav_msgs/Odometry, "odom" -> "base_link":
//   odom frame:  fixed where the rover was at reset, x = forward at reset,
//                y = left, yaw CCW positive. Metres / radians.
//   body frame:  x forward, y left (vx, vy, wz are in this frame).
//
// Speed comes from the wheels: each wheel moves along its steering angle at
// (encoder rad/s * tire radius). Rotation comes from the IMU gyro when it is
// calibrated (much better than wheels, which slip when steering hard), else
// from the wheels. A wheel whose motor is pushing hard but whose encoder reads
// ~0 (encoder dropout at speed) is left out.
//
// Heading drifts slowly (no magnetometer) and position drifts with wheel slip:
// fine for driving around a room, not for absolute navigation.

struct OdomState
{
    float x, y, yaw;        // pose in the odom frame (m, m, rad -pi..pi)
    float vx, vy, wz;       // body velocity (m/s, m/s, rad/s)
    float distance;         // total path length since reset, m
    bool  imu_heading;      // true: heading from the IMU, false: from the wheels
    uint8_t wheels_used;    // wheels that went into the last speed estimate
};

// Call every control loop (core 1).
//   wheel_vel  rad/s, forward positive          (LF, RF, LB, RB)
//   steer_deg  steering angle, CCW positive      (LF, RF, LB, RB)
//   wheel_pwm  motor output, used to spot encoder dropouts
//   imu_ok     IMU calibrated; imu_yaw / imu_wz used only then
void odom_update(const float wheel_vel[4], const float steer_deg[4], const float wheel_pwm[4],
                 bool imu_ok, float imu_yaw, float imu_wz, float dt);

// Zero the pose (here becomes x = y = yaw = 0)
void odom_reset();

const OdomState &odom_state();

#endif
