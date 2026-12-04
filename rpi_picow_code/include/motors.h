#ifndef MOTOR_H
#define MOTOR_H

#include "Arduino.h"
#include "i2c.h"
#include "hardware_configs.h"

class Motor{
 public:
    Motor(int _motor);

    bool write(int dir, int pwm);   // false = motor driver didn't answer
    void enable();
    void disable();


  private:
    int m_motor;
};


#endif