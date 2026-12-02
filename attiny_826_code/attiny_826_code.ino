#include <Wire.h>
#include "motor_config.h"

int dir = 0;
int pwm = 0;
int motor_num = 0;
//bool rec = false;

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2);
void I2C_RxHandler(int howMany);

void setup() {
  pinMode(ENABLE_PIN,OUTPUT);
  delay(10);
  init_motors();
  digitalWrite(ENABLE_PIN, HIGH);
  
  setMotor(0, PWM_1, 0, MDIR_1A, MDIR_1B);
  setMotor(0, PWM_2, 0, MDIR_2A, MDIR_2B);
  setMotor(0, PWM_3, 0, MDIR_3A, MDIR_3B);
  setMotor(0, PWM_4, 0, MDIR_4A, MDIR_4B);

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(I2C_RxHandler);
}

void loop() {
  switch(motor_num){
    case MOTOR1:
       setMotor(dir, PWM_1, pwm, MDIR_1A, MDIR_1B);
       break;
       
    case MOTOR2:
       setMotor(dir, PWM_2, pwm, MDIR_2A, MDIR_2B);
       break;

    case MOTOR3:
       setMotor(dir, PWM_3, pwm, MDIR_3A, MDIR_3B);
       break;

    case MOTOR4:
       setMotor(dir, PWM_4, pwm, MDIR_4A, MDIR_4B);
       break;
       
    case EN:
       digitalWrite(ENABLE_PIN,HIGH);
       break;
       
    case DEN:
       digitalWrite(ENABLE_PIN,LOW);
       break;
  }
  delay(1);
}


void I2C_RxHandler(int howMany) {
  if(howMany == 3){
    while(Wire.available()){
      motor_num = Wire.read();
      dir = Wire.read();
      pwm = Wire.read();
    }
  }
}

void setMotor(int dr, int pwm_pin, int pwm_val, int in1, int in2){
  analogWrite(pwm_pin, pwm_val);
  if(dr == 1){
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else if(dr == 0){
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  else{
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}
