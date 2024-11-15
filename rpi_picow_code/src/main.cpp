#include "Arduino.h"
#include <Servo.h>
#include <WiFi.h>
#include <Wire.h>
#include "Encoder.h"
#include "pid.h"

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "pio_Test.pio"




#define MOTOR_ADDR 9
#define I2C1_SCL 27
#define I2C1_SDA 26
#define I2C0_SCL 21
#define I2C0_SDA 20

#define ENCA 16
#define ENCB 17

#define MOTOR_1 0
#define MOTOR_2 1
#define MOTOR_3 2
#define MOTOR_4 3

#define PWMA 0
#define PWMB 6
#define PWMC 10
#define PWMD 14

void setMotor(int motor_id,int direction,int pwm);


Encoder encoder = Encoder(ENCA,ENCB,533);

PIDController pid_1{500.0, 50.0, 0.0025, 10000, 255};

Servo motor1;

void doA(){encoder.handleA();}
void doB(){encoder.handleB();}

float target = 12.56;
float freq = 2;

float start_time = 0.0;
float curr_time = 0.0;
float dt = 1/freq;

int pos = 0;


int main(void){
  gpio_init(LED_BUILTIN);
  gpio_set_dir(LED_BUILTIN, GPIO_OUT);

  while(true){
    gpio_put(LED_BUILTIN, true);
    sleep_ms(1000);
    gpio_put(LED_BUILTIN,false);
    sleep_ms(1000);
  }
}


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
  setMotor(4,0,0);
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


  setMotor(MOTOR_3, dir,int(fabs(pwm_ctrl)));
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

void setMotor(int motor_id,int direction,int pwm){
  Wire.beginTransmission(MOTOR_ADDR);
  Wire.write(motor_id);
  Wire.write(direction);
  Wire.write(pwm);
  Wire.endTransmission();
}