#include <Arduino.h>

#include "pid.h"
#include "imu.h"
#include "i2c.h"
#include "lowpass_filter.h"
#include "nrf.h"
#include "hardware_configs.h"
#include "software_configs.h"
#include "controller.h"
#include "Encoder.h"
#include "motors.h"

bool Encoder::init_pio_block = false;
Encoder encoder1 = Encoder(pio0, 0, ENCA_1, 533.655);
Encoder encoder2 = Encoder(pio0, 1, ENCA_2, 533.655);
Encoder encoder3 = Encoder(pio0, 2, ENCA_3, 533.655);
Encoder encoder4 = Encoder(pio0, 3, ENCA_4, 533.655);

LowPassFilter lpf_vel1{0.02};
LowPassFilter lpf_vel2{0.02};
LowPassFilter lpf_vel3{0.02};
LowPassFilter lpf_vel4{0.02};

PIDController pid_1{7.0, 10.0, 0.001, 10000, 255};
PIDController pid_2{7.0, 10.0, 0.001, 10000, 255};
PIDController pid_3{7.0, 10.0, 0.001, 10000, 255};
PIDController pid_4{7.0, 10.0, 0.001, 10000, 255};

Servo servo_1;
Servo servo_2;
Servo servo_3;
Servo servo_4;

Motor motor_1(MOTOR_1);
Motor motor_2(MOTOR_2);
Motor motor_3(MOTOR_3);
Motor motor_4(MOTOR_4);

void recieve_data();
void update_encoders();
float compute_velocity_cmd();

LowPassFilter lpf_cmd_vel(0.01);
RF24 radio(CE,CSN);

// Create Unique Address for nrf sensor
// const byte address[][6] = {"00001","00002"};
const uint8_t pipe =0xFF;

#define PAYLOAD_SIZE 32

Commands data_in;
Controller controller;

float DT = 1;
int mode = 4;
int buttonL_state;
int buttonL_last_state;
int buttonR_state;
int buttonR_last_state;
int buttonX_state;
int buttonX_last_state;
// float radius_cmd = 10.0;
float steering_cmd = 0.0;
float velocity_cmd;

void setup(){
  Serial.begin(115200);

  // Init Encoders
    
  // Set Encoders to Quadrature
  encoder1.quadrature = Quadrature::ON;
  encoder2.quadrature = Quadrature::ON;
  encoder3.quadrature = Quadrature::ON;
  encoder4.quadrature = Quadrature::ON;

  // Init Encoders
  encoder1.init();
  encoder2.init();
  encoder3.init();
  encoder4.init();

  // Set Servos
  servo_1.attach(SERVO_1,900,2200);
  servo_2.attach(SERVO_2,900,2200);
  servo_3.attach(SERVO_3,900,2200);
  servo_4.attach(SERVO_4,900,2200);
  
  // Init I2C BUS
  init_i2c_bus();

  init_spi_bus();
  if(!radio.begin(&SPI1)){
    Serial.println("Radio Hardware is not responding");
    // return;
  }
  // radio.openWritingPipe(address[0]);
  radio.setAutoAck(false);
  radio.setPALevel(RF24_250KBPS);
  radio.openReadingPipe(1, pipe);
  radio.startListening();

  // Init mpu
  init_mpu();
  
  float start_time = micros();
  
  delay(1000);
}

void loop() {
  // Update
  update_encoders();  
  recieve_data();

  // Check Modes
  
  // Placeholder for checking if mpu is 90 deg

  buttonL_state = data_in.BUTTON_L;
  buttonR_state = data_in.BUTTON_R;

  if(buttonR_state == 1 && buttonR_last_state== 0){
    mode++;
    if(mode > 2){
      mode = 0;
    }
  }
  if(buttonL_state == 1 && buttonL_last_state== 0){
    mode--;
    if(mode < 0){
      mode = 2;
    }
  }
  if(buttonX_state == 1 && buttonX_last_state== 0){
    mode = 4;
  }
  buttonL_last_state = buttonL_state;
  buttonR_last_state = buttonR_state;
  buttonX_last_state = buttonX_state;
  controller.setState(mode);
  velocity_cmd = compute_velocity_cmd();
  float joy_stick = data_in.JOYSTICK_L_X;
  steering_cmd = mapfloat(joy_stick,0.0,252.0,-17.5,17.5);
  controller.set_target_vel(velocity_cmd);
  controller.set_target_steering_angle(steering_cmd);

  int angle4 = int(mapfloat(controller.rover.steering_angle_left_front  *180/_PI + SERVO4_OFFSET, 0.0, 180.0, 500, 2600));
  int angle3 = int(mapfloat(controller.rover.steering_angle_right_front *180/_PI + SERVO3_OFFSET, 0.0, 180.0, 900, 2600));
  int angle2 = int(mapfloat(controller.rover.steering_angle_left_back   *180/_PI + SERVO2_OFFSET, 0.0, 180.0, 900, 2600));
  int angle1 = int(mapfloat(controller.rover.steering_angle_right_back  *180/_PI + SERVO1_OFFSET, 0.0, 180.0, 500, 2600));

  servo_4.writeMicroseconds(angle4);
  servo_3.writeMicroseconds(angle3);
  servo_2.writeMicroseconds(angle2);
  servo_1.writeMicroseconds(angle1);

  float vel1 = lpf_vel1(encoder1.getVelocity())*M1_POL;
  float vel2 = lpf_vel2(encoder2.getVelocity())*M2_POL;
  float vel3 = lpf_vel3(encoder3.getVelocity())*M3_POL;
  float vel4 = lpf_vel4(encoder4.getVelocity())*M4_POL;

  float pwm_ctrl1 = pid_1(controller.rover.velocity_right_back  - vel1);
  float pwm_ctrl2 = pid_2(controller.rover.velocity_right_front - vel2);
  float pwm_ctrl3 = pid_3(controller.rover.velocity_left_back   - vel3);
  float pwm_ctrl4 = pid_4(-(controller.rover.velocity_left_front  - vel4));

  int dir1 = 0;
  int dir2 = 0;
  int dir3 = 0;
  int dir4 = 0;

  if(pwm_ctrl1 < 0){
      dir1 = 1;
  }
  if(pwm_ctrl2 < 0){
      dir2 = 1;
  }
  if(pwm_ctrl3 < 0){
      dir3 = 1;
  }
  if(pwm_ctrl4 < 0){
      dir4 = 1;
  }
  motor_1.write(dir1,int(fabs(pwm_ctrl1)));
  motor_2.write(dir2,int(fabs(pwm_ctrl2)));
  motor_3.write(dir3,int(fabs(pwm_ctrl3)));
  motor_4.write(dir4,int(fabs(pwm_ctrl4)));

  // Serial.print(" ");
  // Serial.print(angle2);
  Serial.print(" ");
  Serial.print(controller.rover.steering_angle_left_front*180/_PI + SERVO4_OFFSET);
  Serial.print(" ");
  Serial.print(controller.rover.steering_angle_right_front*180/_PI + SERVO3_OFFSET);
  Serial.print(" ");
  Serial.print(controller.rover.steering_angle_left_back*180/_PI + SERVO2_OFFSET);
  Serial.print(" ");
  Serial.print(controller.rover.steering_angle_right_back*180/_PI + SERVO1_OFFSET);
  // Serial.print(" ");
  // Serial.print(radius_cmd);
  // Serial.print(" ");
  // Serial.print(pwm_ctrl4);
  // Serial.print(" ");
  // Serial.print(controller.rover.velocity_right_front*9.55);
  // Serial.print(" ");
  // Serial.print(controller.rover.velocity_left_front *9.55);
  // Serial.print(" ");
  // Serial.print(controller.rover.velocity_right_back *9.55);
  // Serial.print(" ");
  // Serial.print(controller.rover.velocity_left_back  *9.55);
  // Serial.print(" ");
  // Serial.print(steering_cmd);
  // Serial.print(" ");
  // Serial.print(velocity_cmd);
  // Serial.print(" ");
  // Serial.print(vel4);
  // Serial.print(" ");
  // Serial.print(controller.rover.velocity_left_back*9.55);
  Serial.print(" ");
  Serial.print(int(controller.getCurrentState()));
  Serial.println();
  delay(DT);
}

void setup1(){
  pinMode(LED_BUILTIN,OUTPUT);
}

void loop1(){
  digitalWrite(LED_BUILTIN, HIGH);
  delay(200);
  digitalWrite(LED_BUILTIN,LOW);
  delay(200);
}

void recieve_data(){
  while(radio.available()){
    radio.read(&data_in, sizeof(data_in));

  }
}

void update_encoders(){
    encoder1.update();
    encoder2.update();
    encoder3.update();
    encoder4.update();
}

float compute_velocity_cmd(){
    float trigR = mapfloat(data_in.TRIGGER_R,0.0,200.0,0.0,1.1);
    float trigL = mapfloat(data_in.TRIGGER_L,0.0,200.0,0.0,1.1);
    velocity_cmd = lpf_cmd_vel(min(trigR,1.0) - min(trigL,1.0));
    return velocity_cmd;
}