#ifndef HARDWARE_CONFIGS_H
#define HARDWARE_CONFIGS_H

// Motor Controller Addr
#define MOTOR_ADDR 9

// MPU I2C
#define I2C1_SDA 26
#define I2C1_SCL 27

// Motor Controller I2C  
#define I2C0_SDA 20
#define I2C0_SCL 21

// Encoders
#define PPR 533
#define ENCA_1 2
#define ENCB_1 3

#define ENCA_2 14
#define ENCB_2 15

#define ENCA_3 4
#define ENCB_3 5

#define ENCA_4 16
#define ENCB_4 17

// Motors
#define MOTOR_1 0
#define MOTOR_2 2
#define MOTOR_3 1
#define MOTOR_4 3

// Servos
#define SERVO_1 0
#define SERVO_2 1
#define SERVO_3 12
#define SERVO_4 13

// NRF Pins
#define IRQ  6
#define CE   7
#define MISO 8
#define CSN  9
#define SCK  10
#define MOSI 11

// Vehicle Parameters
#define GEARBOX    35.555f
#define WHEEL_BASE 0.17f         // m
#define TRACK_WIDTH 0.12f        // m
#define MAX_WHEEL_VELOCITY 15.0f // rad/s
#define MAX_TURN_RADIUS 10.0     //m
#define MIN_TURN_RADIUS 0.527
#define TIRE_RADIUS 0.04         //m


#endif