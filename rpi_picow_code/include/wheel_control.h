#ifndef WHEEL_CONTROL_H
#define WHEEL_CONTROL_H

#include <Arduino.h>
#include "pid.h"

// Wheel speed controller: feedforward + PID.
//
//   pwm = ks * sign(target) + kv * target  +  PID(target - measured)
//         \_____ feedforward _________/      \___ corrects the rest __/
//
// The feedforward gives (almost) the right PWM for a speed straight away, so
// the PID only has to fix small errors. Measure kv/ks with "sweep" in the
// serial "pid" menu. With kv = ks = 0 this is the plain PID it used to be.
//
// When the target is 0, the integral is dropped immediately and the wheel is
// only braked in proportion to its speed, then switched off once (nearly)
// stopped, so a parked rover doesn't hum or creep.

struct WheelGains
{
    float kp;        // PWM per rad/s of error
    float ki;        // PWM per (rad/s * s)
    float kd;        // PWM per (rad/s / s)
    float kv;        // feedforward: PWM per rad/s of target
    float ks;        // feedforward: PWM to get the motor turning at all
    float i_limit;   // the PID part is limited to +/- this
};

extern const WheelGains WHEEL_GAINS_DEFAULT;

class WheelSpeedController{
  public:
    WheelSpeedController();

    void set_gains(const WheelGains &g);

    // target and measured in rad/s; returns PWM -255..255
    float update(float target, float measured);

    void reset();

  private:
    PIDController m_pid;
    WheelGains m_gains;
};

#endif
