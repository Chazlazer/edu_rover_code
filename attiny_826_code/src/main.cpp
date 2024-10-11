// #include <Arduino.h>
#include <Wire.h>

#define SLAVE_ADDR 9

#define ANSWERSIZE 5

#define PWM_1A 0
#define INA1  1
#define INA2  2

#define LED_PIN 4

// #define INB1 2
// #define INB2 3

// #define INC1 4
// #define INC2 5

// #define IND1 8
// #define IND2 9
int i2c_message = 0;



const int message_length = 3;
// uint8_t i2c_message[message_length];

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2);
void set_cursor(int pos);
void clear_screen();
void recieveEvent();

void setup() {
  Serial1.begin(9600);
  pinMode(LED_PIN, OUTPUT);
  pinMode(INA1, OUTPUT);
  pinMode(INA2, OUTPUT);
  pinMode(PWM_1A, OUTPUT);

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(recieveEvent);
  clear_screen();
  // set_cursor(0);
}

void loop() {
  Serial.write(i2c_message);
  set_cursor(0);
  clear_screen();
  delay(50);
}

void set_cursor(int pos){
  Serial1.write(0xFE);
  Serial1.write(0X46);
  Serial1.write(pos);
  delay(10);
}

void clear_screen(){
  Serial1.write(0xFE);
  Serial1.write(0X51);
  delay(20);
}

void recieveEvent(){
  // Read the recieved data into i2c buffer
  // for(int i = 0; i < message_length && Wire.available(); i++){
  //   i2c_message[i] = Wire.read();
  // }

  i2c_message = Wire.read();

  // Motor 1
  if(i2c_message == 1){
    digitalWrite(LED_PIN, LOW);
  setMotor(i2c_message, PWM_1A, 255, INA1, INA2);
  }
  // Motor 2
  else if(i2c_message == 2){
    setMotor(i2c_message, PWM_1A, 255, INA1, INA2);
  }
  // Motor 3
  else if(i2c_message == 3){
    setMotor(i2c_message, PWM_1A, 255, INA1, INA2);
  }
  // Motor 4
  else if(i2c_message == 4){
    setMotor(i2c_message, PWM_1A, 255, INA1, INA2);
  }
  digitalWrite(LED_PIN,HIGH);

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