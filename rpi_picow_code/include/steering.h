#ifndef STEERING_H
#define STEERING_H

#include <Arduino.h>
#include "pwm_servo.h"

// Steering servos for the four wheels.
//
// Angles are in degrees, in the controller's convention: 0 = straight ahead,
// positive = wheel turned toward the left (CCW seen from above).
//
// Calibration is per wheel AND per pose (set it with the serial calibration
// menu, servo_tool.h):
//   STRAIGHT (Ackerman, double Ackerman)  -> TRIM pulse at 0 deg
//   SIDE  (side mode)                     -> SIDE pulse at +/-90 deg
//   SPIN  (spin mode)                     -> SPIN pulse at the spin angle
//   PARK  (standby)                       -> PARK pulse at the X pose
// Steering away from a pose's angle moves the pulse by US_PER_DEG per degree.
// The pulse is always kept inside the wheel's MIN..MAX.
//
// Big moves (e.g. switching mode) are staggered: wheels in stagger group 0
// move first, group 1 SERVO_STAGGER_MS later, so the servo horns don't swing
// into each other. moving() is true meanwhile so the drive motors can be held.

enum WheelId { WHEEL_LF = 0, WHEEL_RF, WHEEL_LB, WHEEL_RB, WHEEL_COUNT };

enum SteerPose { POSE_STRAIGHT = 0, POSE_SIDE, POSE_SPIN, POSE_PARK, POSE_COUNT };

const char *wheel_name(int wheel);          // "LF", "RF", "LB", "RB"
int wheel_from_name(const char *name);      // -1 if not a wheel name
const char *pose_name(int pose);            // "TRIM", "SIDE", "SPIN", "PARK"

// Pose a drive mode uses (controller.h mode numbers)
int pose_for_mode(int mode);

struct ServoCal
{
    int min_us;
    int max_us;
    int pose_us[POSE_COUNT];   // TRIM, SIDE, SPIN, PARK pulses
    float us_per_deg;          // signed
};

// Calibration from software_configs.h
extern const ServoCal SERVO_CAL_DEFAULT[WHEEL_COUNT];

// Wheel angle (deg) a pose corresponds to, e.g. SIDE = -90 for LF, +90 for RF
float pose_angle_deg(int wheel, int pose);

// Pulse for an angle in a pose, clamped to min..max; and back again
int servo_cal_deg_to_us(int wheel, const ServoCal &cal, int pose, float deg);
float servo_cal_us_to_deg(int wheel, const ServoCal &cal, int pose, int us);

// ---- The functions below use the active calibration (control core only) ----

// Replace a wheel's active calibration (ignored if it doesn't make sense)
void steering_set_cal(int wheel, const ServoCal &cal);

// Allowed angle range for a wheel (WHEEL_x_MIN/MAX_DEG)
float steering_min_deg(int wheel);
float steering_max_deg(int wheel);

// Fit a wheel command into its allowed range. A wheel pointing at angle A rolls
// along the same line as at A +/- 180, just backwards, so if A is out of range
// but A +/- 180 is in range, use that and reverse the wheel's speed.
// If neither fits, the angle is clamped to the nearest limit.
void steering_fit_to_limits(int wheel, float &angle_deg, float &speed);

class SteeringServos{
  public:
    void begin();

    // Which pose's calibration to use (call before update)
    void set_pose(int pose) { m_pose = pose; }

    // Call once per loop with the wanted angle for each wheel (LF, RF, LB, RB)
    void update(const float target_deg[WHEEL_COUNT]);

    // Calibration menu: hold wheels at given pulses, ignoring their targets
    // (kept within SERVO_TEST_MIN_US..SERVO_TEST_MAX_US). 0 = not held.
    void set_holds(const int us[WHEEL_COUNT]);

    float output_deg(int wheel) const { return m_out[wheel]; }   // angle being sent
    int output_us(int wheel) const { return m_out_us[wheel]; }   // pulse being sent (0 = none)

    // True during a staggered move and for SERVO_SETTLE_MS afterwards
    bool moving() const;

  private:
    PwmServo m_servo[WHEEL_COUNT];
    float m_out[WHEEL_COUNT] = {0, 0, 0, 0};
    int m_out_us[WHEEL_COUNT] = {0, 0, 0, 0};
    bool m_has_output[WHEEL_COUNT] = {false, false, false, false};
    bool m_staggering = false;
    uint32_t m_stagger_start_ms = 0;
    uint32_t m_settle_until_ms = 0;
    int m_pose = POSE_PARK;
    int m_last_pose = -1;
    int m_hold_us[WHEEL_COUNT] = {0, 0, 0, 0};

    void write(int wheel, float deg);
    void write_us(int wheel, int us);
};

#endif
