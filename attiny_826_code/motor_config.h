#include "Arduino.h"

#define MOTOR1  0
#define MOTOR2  1
#define MOTOR3  2
#define MOTOR4  3

#define EN      4
#define DEN     5

#define PWM_2   0
#define MDIR_2B 2
#define MDIR_2A 3

#define PWM_1   1
#define MDIR_1A 5
#define MDIR_1B 6

#define PWM_3   7
#define MDIR_3A 10
#define MDIR_3B 11

#define PWM_4   16
#define MDIR_4A 12
#define MDIR_4B 13

#define SLAVE_ADDR 9
#define ENABLE_PIN 14
#define MOTOR_FREQ 20000

void init_motors();
