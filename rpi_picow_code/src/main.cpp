// #include <Servo.h>
#include <WiFi.h>
#include <Wire.h>
#include "Encoder.h"
#include "pid.h"

#define MOTOR_CONTROLL_ADDR 0x09

#define I2C1_SCL 26
#define I2C1_SDA 27

#define ENCA 2
#define ENCB 3

#define MOTOR_1 0
#define MOTOR_2 2
#define MOTOR_3 3
#define MOTOR_4 4

#define PWMA 0
#define PWMB 6
#define PWMC 10
#define PWMD 14


void setMotor(int  motor_id, int  direction, int  pwm);


Encoder encoder = Encoder(2,3,540);

PIDController pid_1{500.0, 50.0, 0.0025, 10000, 255};

void doA(){encoder.handleA();}
void doB(){encoder.handleB();}

float target = 12.56;
float freq = 2;

float start_time = 0.0;
float curr_time = 0.0;
float dt = 1/freq;


// Servo motor1;
int pos = 0;


void setup(){

  // Setup Pins
  pinMode(LED_BUILTIN,OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  
  // Init I2C BUS
  Wire.setSCL(I2C1_SCL);
  Wire.setSDA(I2C1_SDA);
  Wire.begin();

  // Init Serial
  Serial.begin(115200);
  // Serial.print("Init");
  // motor1.attach(0, 500, 2400);

  // Serial.println("Sending 0");
  // motor1.write(0);

  // enable/disable quadrature mode
  encoder.quadrature = Quadrature::ON;

  // check if you need internal pullups
  encoder.pullup = Pullup::USE_EXTERN;

  // initialise encoder hardware
  encoder.init();
  // hardware interrupt enable
  encoder.enableInterrupts(doA, doB);

  float start_time = micros();
}

void loop() {
  encoder.update();

  target = 12.55*sin(micros()/1e6);
  float angle = encoder.getAngle();

  float pwm_ctrl = pid_1(target - angle);
  
  int dir = 1;
  if(pwm_ctrl < 0){
    dir = 0;
  }
  
  // display the angle and the angular velocity to the terminal


  setMotor(MOTOR_1, dir,fabs(pwm_ctrl));
  Serial.print(target);
  Serial.print(" ");
  Serial.print(angle);
  Serial.print(" ");
  Serial.println(pwm_ctrl);
}

// void setup1(){
  // pinMode(INA1, OUTPUT);
  // pinMode(INA2, OUTPUT);
  // pinMode(PWMA, OUTPUT);

  // pinMode(ENCA, INPUT);
  // pinMode(ENCB, INPUT);
  // attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);
// }

// void loop1(){
//   Serial.println("Core 2");
//   delay(1500);
// }

void setMotor(int  motor_id, int  direction, int  pwm){
  int i2c_message = direction;
  Wire.beginTransmission(MOTOR_CONTROLL_ADDR);
  Wire.write(i2c_message);
  Wire.endTransmission();
}