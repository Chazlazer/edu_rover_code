#include <Arduino.h>

#include <Servo.h>

#include "pid.h"
#include "imu.h"
#include "i2c.h"
#include "motor.h"
// #include "Encoder.h"

#include "hardware_configs.h"

Encoder encoder = Encoder(ENCA,ENCB,533);

PIDController pid_1{500.0, 50.0, 0.0025, 10000, 255};

Motor motor;

Servo motor1;

void doA(){encoder.handleA();}
void doB(){encoder.handleB();}

float target = 12.56;
float freq = 2;

float start_time = 0.0;
float curr_time = 0.0;
float dt = 1/freq;

int pos = 0;


void setup(){

  // Setup Pins
  pinMode(LED_BUILTIN,OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  
  // Init I2C BUS
  init_i2c_bus();

  // Init mpu
  init_mpu();

  // Init Serial
  Serial.begin(115200);

  // enable/disable quadrature mode
  encoder.quadrature = Quadrature::ON;

  // check if you need internal pullups
  encoder.pullup = Pullup::USE_EXTERN;

  // initialise encoder hardware
  encoder.init();
  // hardware interrupt enable
  encoder.enableInterrupts(doA, doB);

  float start_time = micros();
  // setMotor(5,0,0);
  delay(2000);
  motor.setMotor(4,0,0);
}

void loop() {
  encoder.update();

  target = 12.57*sin(1.3*micros()/1e6);
  float angle = encoder.getAngle();

  float pwm_ctrl = pid_1(target - angle);
  
  int dir = 1;
  if(pwm_ctrl < 0){
    dir = 0;
  }
  
  // display the angle and the angular velocity to the terminal


  motor.setMotor(MOTOR_3, dir,int(fabs(pwm_ctrl)));
  Serial.print(target);
  Serial.print(" ");
  Serial.print(angle);
  Serial.print(" ");
  Serial.print(-20);
  Serial.print(" ");
  Serial.print(20);
  Serial.print(" ");
  Serial.println(encoder.getVelocity()*9.55);
}

void setup1(){
  motor1.attach(0, 500, 2400);
}

void loop1(){
  motor1.write(0);
  delay(500);
  motor1.write(180);
  delay(500);
}