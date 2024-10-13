#include <Arduino.h>
#include <Wire.h>
#include "motor_config.h"

#define SLAVE_ADDR 9
#define LED_PIN 4

int i2c_buf[3];
int direction = 0;
int pwm = 0;
int motor = 0;

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2);
void receiveEvent();

void setup() {
  pinMode(LED_PIN, OUTPUT);
  init_motors();

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(receiveEvent);
}

void loop() {
  switch(motor){
    case MOTOR1:
       setMotor(direction, PWM_1A, pwm, IN_1A1, IN_1A2);
       
    case MOTOR2:
       setMotor(direction, PWM_1B, pwm, IN_1B1, IN_1B2);

    case MOTOR3:
       setMotor(direction, PWM_2A, pwm, IN_2A1, IN_2A2);

    case MOTOR4:
       setMotor(direction, PWM_2B, pwm, IN_2B1, IN_2B2);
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