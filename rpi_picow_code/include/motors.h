#ifndef MOTOR_H
#define MOTOR_H

#include "Arduino.h"
#include "i2c.h"
#include "hardware_configs.h"

class Motor{
 public:
    Motor(int _motor);

    void write(int dir, int pwm);
    void enable();
    void disable();


  private:
    int m_motor;
};


#endif