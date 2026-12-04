#include <Arduino.h>
#include "drive_input.h"
#include "software_configs.h"

// Trigger byte (0-255) -> 0..1 with a small deadzone and an expo curve,
// so the first part of the pull gives fine low-speed control.
static float trigger_curve(byte raw){
    float x = raw / 255.0f;
    if(x < TRIGGER_DEADZONE) return 0.0f;
    x = (x - TRIGGER_DEADZONE) / (TRIGGER_FULL - TRIGGER_DEADZONE);
    if(x > 1.0f) x = 1.0f;
    return THROTTLE_EXPO * x * x * x + (1.0f - THROTTLE_EXPO) * x;
}

// Move value toward target by at most max_step
static float approach(float value, float target, float max_step){
    if(value < target) return min(value + max_step, target);
    return max(value - max_step, target);
}

float drive_speed_cmd(const Commands &cmd, bool link_ok){
    static float speed = 0.0f;          // current command, -1..1
    static uint32_t prev_us = micros();

    uint32_t now_us = micros();
    float dt = (now_us - prev_us) * 1e-6f;
    prev_us = now_us;
    if(dt > 0.1f) dt = 0.1f;            // don't jump after a long pause

    // Lost the controller: stop right away rather than coasting
    if(!link_ok){
        speed = 0.0f;
        return speed;
    }

    float gas   = trigger_curve(cmd.TRIGGER_R);
    float brake = trigger_curve(cmd.TRIGGER_L);

    float target, rate;
    if(speed > STOPPED_SPEED){
        // Moving forward: LT brakes, otherwise follow RT
        if(brake > 0.0f){ target = 0.0f;  rate = BRAKE_RATE * brake; }
        else            { target = gas;   rate = (gas > speed) ? ACCEL_RATE : COAST_RATE; }
    }
    else if(speed < -STOPPED_SPEED){
        // Reversing: RT brakes, otherwise follow LT
        float reverse = -brake * REVERSE_MAX;
        if(gas > 0.0f){ target = 0.0f;    rate = BRAKE_RATE * gas; }
        else          { target = reverse; rate = (reverse < speed) ? ACCEL_RATE : COAST_RATE; }
    }
    else{
        // Stopped: RT drives forward, LT drives in reverse (RT wins if both)
        if(gas > 0.0f)        target = gas;
        else if(brake > 0.0f) target = -brake * REVERSE_MAX;
        else                  target = 0.0f;
        rate = ACCEL_RATE;
    }

    speed = approach(speed, target, rate * dt);
    return speed;
}

float drive_steering_cmd(const Commands &cmd){
    // Stick byte (0-255, 127.5 = centre) -> -1..1, with a deadzone so stick
    // drift doesn't twitch the wheels
    float x = (cmd.JOYSTICK_L_X - 127.5f) / 127.5f;
    if(fabsf(x) < STICK_DEADZONE) return 0.0f;
    x = (x - copysignf(STICK_DEADZONE, x)) / (1.0f - STICK_DEADZONE);
    x = constrain(x, -1.0f, 1.0f);
    // Controller convention: positive angle = turn LEFT. Stick right is
    // positive, so flip it: stick right -> negative angle -> turn right.
    return -x * MAX_STEER_DEG;
}
