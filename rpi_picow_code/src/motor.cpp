#include "motor.h"
#include "hardware_configs.h"
#include "i2c.h"

Motor::Motor(){
  
}

void Motor::setMotor(int motor_id,int direction,int pwm){
  Wire.beginTransmission(MOTOR_ADDR);
  Wire.write(motor_id);
  Wire.write(direction);
  Wire.write(pwm);
  Wire.endTransmission();
}