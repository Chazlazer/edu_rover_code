#include "motor_config.h"
void init_motors(){
    // Motor 1
    pinMode(IN_1A1, OUTPUT);
    pinMode(IN_1A2, OUTPUT);
    pinMode(PWM_1A, OUTPUT);

    // Motor 2
    pinMode(IN_1B1, OUTPUT);
    pinMode(IN_1B2, OUTPUT);
    pinMode(PWM_1B, OUTPUT);

    // Motor 3
    pinMode(IN_2A1, OUTPUT);
    pinMode(IN_2A2, OUTPUT);
    pinMode(PWM_2A, OUTPUT);

    // Motor 3
    pinMode(IN_2B1, OUTPUT);
    pinMode(IN_2B2, OUTPUT);
    pinMode(PWM_2B, OUTPUT);
}