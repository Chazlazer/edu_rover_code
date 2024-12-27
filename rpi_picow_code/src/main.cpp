#include <Servo.h>
#include <WiFi.h>
#include <Wire.h>
#include "Encoder.h"
#include "pid.h"
#include "lowpass_filter.h"
#include "hardware_configs.h"


void setMotor(int motor_id,int direction,int pwm);


Encoder encoder1 = Encoder(ENC1A,ENC1B,533);
Encoder encoder2 = Encoder(ENC2A,ENC2B,533);
Encoder encoder3 = Encoder(ENC3A,ENC3B,533);
Encoder encoder4 = Encoder(ENC4A,ENC4B,533);
LowPassFilter lpf_vel{0.01};
PIDController pid_1{5.0, 10.0, 0.0, 1000, 255};

Servo motor1;

void doA1(){encoder1.handleA();}
void doB1(){encoder1.handleB();}

void doA2(){encoder2.handleA();}
void doB2(){encoder2.handleB();}

void doA3(){encoder3.handleA();}
void doB3(){encoder3.handleB();}

void doA4(){encoder4.handleA();}
void doB4(){encoder4.handleB();}


float target = 12.56;
float freq = 2;

float start_time = 0.0;
long curr_time = 0.0;
float dt = 1/freq;

int pos = 0;


void setup(){

  // Setup Pins
  pinMode(LED_BUILTIN,OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  
  // Init I2C BUS
  Wire.setSCL(I2C0_SCL);
  Wire.setSDA(I2C0_SDA);
  Wire.begin();
  // Wire1.setSCL(I2C1_SCL);
  // Wire1.setSDA(I2C1_SDA);
  // Wire1.begin();

  // Init Serial
  Serial.begin(115200);

  // enable/disable quadrature mode
  encoder1.quadrature = Quadrature::ON;
  encoder2.quadrature = Quadrature::ON;
  encoder3.quadrature = Quadrature::ON;
  encoder4.quadrature = Quadrature::ON;

  // check if you need internal pullups
  encoder1.pullup = Pullup::USE_EXTERN;
  encoder2.pullup = Pullup::USE_EXTERN;
  encoder3.pullup = Pullup::USE_EXTERN;
  encoder4.pullup = Pullup::USE_EXTERN;

  // initialise encoder hardware
  encoder1.init();
  encoder2.init();
  encoder3.init();
  encoder4.init();
  // hardware interrupt enable
  encoder1.enableInterrupts(doA1, doB1);
  encoder2.enableInterrupts(doA2, doB2);
  encoder3.enableInterrupts(doA3, doB3);
  encoder4.enableInterrupts(doA4, doB4);

  float start_time = micros();
  // setMotor(5,0,0);
  // delay(2000);
  setMotor(4,0,0);
}

void loop() {
  
  encoder1.update();
  encoder2.update();
  encoder3.update();
  encoder4.update();
  curr_time = micros();

  target = 100*(sin(curr_time/1e6));

  float angle1 = encoder1.getAngle();
  float angle2 = encoder2.getAngle();
  float angle3 = encoder3.getAngle();
  float angle4 = encoder4.getAngle();
  float vel = encoder4.getVelocity();

  float pwm_ctrl = pid_1(target - lpf_vel(vel*9.55));
  
  int dir = 0;
  if(pwm_ctrl < 0){
    dir = 1;
  }
  
  // display the angle and the angular velocity to the terminal


  setMotor(MOTOR_1, dir,int(fabs(pwm_ctrl)));
  Serial.print(target);
  Serial.print(" ");
  Serial.print(120);
  Serial.print(" ");
  Serial.print(-120);
  Serial.print(" ");
  Serial.print(angle1);
  Serial.print(" ");
  Serial.print(angle2);
  Serial.print(" ");
  Serial.print(angle3);
  Serial.print(" ");
  Serial.print(angle4);
  Serial.print(" ");
  Serial.println(lpf_vel(vel*9.55));

  delay(1);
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

void setMotor(int motor_id,int direction,int pwm){
  Wire.beginTransmission(MOTOR_ADDR);
  Wire.write(motor_id);
  Wire.write(direction);
  Wire.write(pwm);
  Wire.endTransmission();
}