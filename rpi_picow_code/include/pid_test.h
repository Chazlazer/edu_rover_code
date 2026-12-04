#ifndef PID_TEST_H
#define PID_TEST_H

#include <Arduino.h>
#include "wheel_control.h"

// Wheel speed tests for the serial "pid" menu. They run on the control core
// (core 1), which records the results; the menu (core 0) reads them once a
// test reports done.
//
// Wheel order everywhere here: LF, RF, LB, RB. PWM is "forward positive"
// (the motor 4 sign flip is handled in main.cpp).

enum PidTestType { PID_TEST_IDLE = 0, PID_TEST_STEP, PID_TEST_SWEEP };

#define PID_STEP_HOLD_MS   1500   // step: target held this long...
#define PID_STEP_REST_MS   1000   // ...then 0 for this long
#define PID_STEP_SAMPLES   ((PID_STEP_HOLD_MS + PID_STEP_REST_MS) / 4 + 16)

#define PID_SWEEP_STEP     15     // sweep: PWM 0, 15, 30 ... 255
#define PID_SWEEP_LEVELS   (255 / PID_SWEEP_STEP + 1)
#define PID_SWEEP_LEVEL_MS 500    // each level held this long
#define PID_SWEEP_AVG_MS   250    // speed averaged over the end of each level

struct PidStepSample
{
    uint16_t t_ms;
    float target;
    float vel[4];
    float pwm[4];
};

struct PidTestResults
{
    int type;
    float value;                    // step target
    // step
    int n_samples;
    PidStepSample samples[PID_STEP_SAMPLES];
    // sweep
    int n_levels;
    int level_pwm[PID_SWEEP_LEVELS];
    float level_vel[4][PID_SWEEP_LEVELS];
};

// Results of the last finished test; valid when pid_test_done_seq() equals the
// seq the test was started with.
extern PidTestResults pid_test_results;
uint32_t pid_test_done_seq();

// Control core, once per loop while the pid menu is open.
//   seq/type/value: the latest test request (new seq = start it)
//   steering_busy:  wheels still swinging, don't start yet
//   vel:            measured wheel speeds (rad/s)
//   wc:             the wheel controllers (gains already set)
// Fills target (rad/s, for telemetry) and pwm (-255..255) for each wheel.
void pid_test_update(uint32_t seq, int type, float value, bool steering_busy,
                     const float vel[4], WheelSpeedController wc[4],
                     float target[4], float pwm[4]);

#endif
