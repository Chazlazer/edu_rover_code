#include "wheel_control.h"
#include "software_configs.h"

const WheelGains WHEEL_GAINS_DEFAULT = {
    WHEEL_KP, WHEEL_KI, WHEEL_KD, WHEEL_KV, WHEEL_KS, WHEEL_I_LIMIT
};

WheelSpeedController::WheelSpeedController()
    : m_pid(WHEEL_KP, WHEEL_KI, WHEEL_KD, WHEEL_OUTPUT_RAMP, WHEEL_I_LIMIT)
    , m_gains(WHEEL_GAINS_DEFAULT)
{
}

void WheelSpeedController::set_gains(const WheelGains &g){
    m_gains = g;
    m_pid.P = g.kp;
    m_pid.I = g.ki;
    m_pid.D = g.kd;
    m_pid.limit = g.i_limit;   // PIDController limits both its integral and output to this
}

void WheelSpeedController::reset(){
    m_pid.reset();
}

float WheelSpeedController::update(float target, float measured){
    // Target 0: drop any built-up integral right away (it otherwise keeps
    // pushing and the wheel creeps), brake in proportion to speed, and switch
    // the motor off once it has (nearly) stopped
    if(fabsf(target) < 1e-3f){
        m_pid.reset();
        if(fabsf(measured) < WHEEL_STOP_VEL) return 0.0f;
        return constrain(-m_gains.kp * measured, -m_gains.i_limit, m_gains.i_limit);
    }

    float ff = m_gains.kv * target;
    if(target > 1e-3f)       ff += m_gains.ks;
    else if(target < -1e-3f) ff -= m_gains.ks;

    float out = ff + m_pid(target - measured);
    return constrain(out, -255.0f, 255.0f);
}
