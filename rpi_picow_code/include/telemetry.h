#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <Arduino.h>

// Wireless telemetry over UDP (port TELEMETRY_PORT).
// A computer on the EduRover hotspot sends any packet (e.g. "SUB") to subscribe.
// The rover then replies with:
//   - one header line starting with '#' for every subscribe packet
//   - one CSV data line every TELEMETRY_INTERVAL_MS
// Streaming stops TELEMETRY_TIMEOUT_MS after the last subscribe packet, so the
// viewer should re-send "SUB" about once a second.
// See tools/rover_telemetry.py.

// Wheel order everywhere: LF, RF, LB, RB
struct WheelTelemetry
{
    float vel_target;   // rad/s
    float vel_measured; // rad/s
    float pwm;          // PID output, -255..255
    float steer_deg;    // steering angle from the controller, degrees
    int servo_us;       // pulse sent to the steering servo (serial menu only, not sent over UDP)
};

struct TelemetryData
{
    uint32_t t_ms;
    int mode;
    float speed_cmd;    // -1..1
    float steer_cmd;    // degrees
    bool link;          // controller packets arriving
    uint32_t loop_us;   // control work time of the last loop (core 1)
    float bat_v;        // battery voltage (smoothed)
    float bat_pct;      // estimated charge, 0-100
    WheelTelemetry wheel[4];

    // Odometry (odom frame, ROS conventions: x fwd, y left, yaw CCW +)
    float x, y, yaw;        // m, m, rad
    float vx, vy, wz;       // body frame: m/s, m/s, rad/s
    // IMU
    int imu;                // 0 = not found, 1 = calibrating (keep still), 2 = OK
    float roll, pitch;      // rad
    bool tipped;            // tipped over: motors cut
};

void telemetry_init();

// Call once per loop; sends only when subscribed and the interval has passed.
void telemetry_update(const TelemetryData &d);

#endif
