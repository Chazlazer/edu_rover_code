#include <Wire.h>
#include "motor_config.h"

#define SLAVE_ADDR 9
#define ENABLE_PIN 14

int i2c_buf[3];
int direction = 0;
int pwm = 0;
int motor = 0;
bool rec = false;

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2);
void receiveEvent();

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
  Wire.onReceive(receiveEvent);
  delay(10);
}

void loop() {
  switch(motor){
    case MOTOR1:
       setMotor(direction, PWM_1, pwm, MDIR_1A, MDIR_1B);
       rec = true;
    case MOTOR2:
       setMotor(direction, PWM_2, pwm, MDIR_2A, MDIR_2B);
       rec = true;
    case MOTOR3:
       setMotor(direction, PWM_3, pwm, MDIR_3A, MDIR_3B);
       rec = true;
    case MOTOR4:
       setMotor(direction, PWM_4, pwm, MDIR_4A, MDIR_4B);
       rec = true;
  }
  if(! rec){
    digitalWrite(ENABLE_PIN,LOW);
    rec = false;
  }else{
    rec = true;
  }
}


void receiveEvent(int howMany) {
  for(int i = 0; i<howMany; i++){
    i2c_buf[i] = Wire.read();
  }
  motor = i2c_buf[0];
  direction = i2c_buf[1];
  pwm = i2c_buf[2];
}

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2){
  analogWrite(pwm_pin, pwm_val);
  if(dir == 1){
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else if(dir == 0){
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  else{
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
}