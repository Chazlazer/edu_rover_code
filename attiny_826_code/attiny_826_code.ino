#include <Wire.h>
#include "motor_config.h"

// I2C protocol (from the Pico): 3 bytes per command = motor/command, dir, pwm
//   motor 0..3: set that motor's direction (1/0, anything else = coast) and PWM
//   EN (4) / DEN (5): enable / disable the motor driver
//
// Every motor has its own slot, so back-to-back commands for different motors
// are all applied (before, only the last one survived and the rest were lost).

#define WATCHDOG_MS 250   // no command for this long -> all motors stop

static const uint8_t PWM_PIN[4] = {PWM_1,   PWM_2,   PWM_3,   PWM_4};
static const uint8_t IN1_PIN[4] = {MDIR_1A, MDIR_2A, MDIR_3A, MDIR_4A};
static const uint8_t IN2_PIN[4] = {MDIR_1B, MDIR_2B, MDIR_3B, MDIR_4B};

volatile uint8_t cmd_dir[4] = {0, 0, 0, 0};
volatile uint8_t cmd_pwm[4] = {0, 0, 0, 0};
volatile bool    cmd_new[4] = {false, false, false, false};
volatile int8_t  enable_cmd = -1;          // -1 none, 1 enable, 0 disable
volatile uint32_t last_cmd_ms = 0;

bool stopped_by_watchdog = true;

void setMotor(int dir, int pwm_pin, int pwm_val, int in1, int in2);
void I2C_RxHandler(int howMany);

void setup() {
  pinMode(ENABLE_PIN, OUTPUT);
  delay(10);
  init_motors();
  digitalWrite(ENABLE_PIN, HIGH);

  for(uint8_t m = 0; m < 4; m++){
    setMotor(0, PWM_PIN[m], 0, IN1_PIN[m], IN2_PIN[m]);
  }

  Wire.begin(SLAVE_ADDR);
  Wire.onReceive(I2C_RxHandler);
}

void loop() {
  // Apply every motor that got a new command
  for(uint8_t m = 0; m < 4; m++){
    if(cmd_new[m]){
      noInterrupts();
      uint8_t d = cmd_dir[m];
      uint8_t p = cmd_pwm[m];
      cmd_new[m] = false;
      interrupts();
      setMotor(d, PWM_PIN[m], p, IN1_PIN[m], IN2_PIN[m]);
      stopped_by_watchdog = false;
    }
  }

  if(enable_cmd >= 0){
    digitalWrite(ENABLE_PIN, enable_cmd ? HIGH : LOW);
    enable_cmd = -1;
  }

  // Watchdog: the Pico normally sends every few ms. If it stops (crash, reset,
  // unplugged), don't leave the motors running at their last speed.
  noInterrupts();
  uint32_t last = last_cmd_ms;
  interrupts();
  if(!stopped_by_watchdog && (millis() - last) > WATCHDOG_MS){
    for(uint8_t m = 0; m < 4; m++){
      setMotor(0, PWM_PIN[m], 0, IN1_PIN[m], IN2_PIN[m]);
    }
    stopped_by_watchdog = true;
  }
}

void I2C_RxHandler(int howMany) {
  // Normally exactly one 3-byte command per transfer, but handle several
  while(Wire.available() >= 3){
    uint8_t m = Wire.read();
    uint8_t d = Wire.read();
    uint8_t p = Wire.read();
    if(m < 4){
      cmd_dir[m] = d;
      cmd_pwm[m] = p;
      cmd_new[m] = true;
    }else if(m == EN){
      enable_cmd = 1;
    }else if(m == DEN){
      enable_cmd = 0;
    }
    last_cmd_ms = millis();
  }
  // Drop any incomplete leftover bytes
  while(Wire.available()) Wire.read();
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
