#pragma once
// #ifndef MOTOR_H
// #define MOTOR_H

#include "Arduino.h"
#include "Encoder.h"

class Motor
// :
    // public Encoder

{
public:
    Motor();
    // ~Motor();
    void setMotor(int motor_id,int direction,int pwm);
    // void get_velocity();
    // void get_position();
};
    

// #endif