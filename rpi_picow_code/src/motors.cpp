#include "motors.h"


/*
  Encoder(int encA, int encB , int cpr, int index)
  - encA, encB    - encoder A and B pins
  - cpr           - counts per rotation number (cpm=ppm*4)
  - index pin     - (optional input)
*/

Motor::Motor(int _motor){
  m_motor = _motor;
}

void Motor::enable(){
    Wire.beginTransmission(MOTOR_ADDR);
    Wire.write(4);
    Wire.write(0);
    Wire.write(0);
    Wire.endTransmission();
}

void Motor::disable(){
    Wire.beginTransmission(MOTOR_ADDR);
    Wire.write(5);
    Wire.write(0);
    Wire.write(0);
    Wire.endTransmission();
}

bool Motor::write(int dir, int pwm){
    Wire.beginTransmission(MOTOR_ADDR);
    Wire.write(m_motor);
    Wire.write(dir);
    Wire.write(pwm);
    return Wire.endTransmission() == 0;
}
