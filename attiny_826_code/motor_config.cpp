#include "motor_config.h"
void init_motors(){
    // Motor 1
    pinMode(MDIR_1A, OUTPUT);
    pinMode(MDIR_1B, OUTPUT);
    pinMode(PWM_1, OUTPUT);

    // Motor 2
    pinMode(MDIR_2A, OUTPUT);
    pinMode(MDIR_2B, OUTPUT);
    pinMode(PWM_2, OUTPUT);

    // Motor 3
    pinMode(MDIR_3A, OUTPUT);
    pinMode(MDIR_3B, OUTPUT);
    pinMode(PWM_3, OUTPUT);

    // Motor 4
    pinMode(MDIR_4A, OUTPUT);
    pinMode(MDIR_4B, OUTPUT);
    pinMode(PWM_4, OUTPUT);
}
