#ifndef SHARED_STATE_H
#define SHARED_STATE_H

#include <Arduino.h>
#include "commands.h"
#include "telemetry.h"
#include "steering.h"
#include "wheel_control.h"

// Data passed between the two cores.
//   Core 0: Wi-Fi link, telemetry, battery, status LED, serial debug
//   Core 1: drive control (encoders, steering, PID, motors)
// Everything is copied in and out under a mutex, so neither core ever reads a
// half-written struct. The copies are tiny, so the lock is held for ~1 us.

// ---- Core 0 -> core 1 ----
// Latest controller packet, link status and battery charge.
void shared_put_input(const Commands &cmd, bool link_ok, float bat_pct);

// Copy out the latest input. If core 0 hasn't refreshed it within
// LINK_TIMEOUT_MS (e.g. core 0 stalled), cmd is neutral and link_ok is false,
// so the rover stops even if the Wi-Fi side locks up.
void shared_get_input(Commands &cmd, bool &link_ok, float &bat_pct);

// ---- Core 1 -> core 0 ----
// Snapshot of the control loop for telemetry and serial debug.
void shared_put_telemetry(const TelemetryData &d);

// False until core 1 has published its first snapshot.
bool shared_get_telemetry(TelemetryData &d);

// ---- Calibration menu (core 0) -> control (core 1) ----
struct CalMenuCmd
{
    bool active;       // menu open: ignore the controller, motors off
    int mode;          // drive mode to pose the wheels in (controller.h numbers)
    float steer_deg;   // steering command to apply in that mode
    int hold_us[WHEEL_COUNT];   // per wheel: pulse to hold ("set"/"raw"), 0 = follow the pose
};
void shared_put_servo(const CalMenuCmd &menu, const ServoCal cal[WHEEL_COUNT]);

// False until the menu has published anything (then use the defaults)
bool shared_get_servo(CalMenuCmd &menu, ServoCal cal[WHEEL_COUNT]);

// ---- PID menu (core 0) -> control (core 1) ----
struct PidMenuCmd
{
    bool active;      // menu open: controller ignored, wheels straight, motors run tests only
    uint32_t seq;     // bumped for every test request
    int test;         // PidTestType
    float value;      // step target, rad/s
};
// Gains are always published (also with the menu closed) and used for driving
void shared_put_pid(const PidMenuCmd &menu, const WheelGains &gains);

// False until the PID menu has published anything (then use the defaults)
bool shared_get_pid(PidMenuCmd &menu, WheelGains &gains);

#endif
