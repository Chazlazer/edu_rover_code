#ifndef HARDWARE_CONFIGS_H
#define HARDWARE_CONFIGS_H

// Motor Controller Addr
#define MOTOR_ADDR 9

// MPU I2C
#define I2C1_SDA 26
#define I2C1_SCL 27

// IMU (MPU9250 / MPU6500) on I2C1
#define IMU_I2C_ADDR     0x68
#define IMU_I2C_CLOCK_HZ 400000   // IMU bus only; 14 bytes at 200 Hz needs fast mode
#define IMU_INT_PIN      22       // data-ready interrupt (-1 = not wired, poll instead)
// How the chip is mounted: which chip axis points forward / left on the rover.
// 1 = +X, 2 = +Y, 3 = +Z, negative = the opposite direction (e.g. -2 = -Y).
// Check: rover level -> roll/pitch ~0; nose down -> pitch +; turn left -> yaw +.
#define IMU_AXIS_FORWARD -2   // chip -Y points forward
#define IMU_AXIS_LEFT     1   // chip +X points out the left side (so +Z is up)

// I2C speed for both buses. 400 kHz (fast mode) cuts the 4 motor writes from
// ~2 ms to ~0.5 ms per loop. Set back to 100000 if the motor driver acts up.
#define I2C_CLOCK_HZ   100000   // try 400000 once the motor driver is answering again
#define I2C_TIMEOUT_MS 5        // give up on a transfer after this long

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

// Battery sense: 7.4V -> R6 100k -> GP28 (ADC2) -> R7 10k -> GND
// (With R7 = 1k the rover read 73.6 V; 10k gives a sensible 8.0 V. Check R7
// on the board, then trim with BATTERY_CALIBRATION against a multimeter.)
#define BATTERY_PIN           28
#define BATTERY_DIVIDER_RATIO ((100.0f + 10.0f) / 10.0f)  // (R6 + R7) / R7
#define BATTERY_ADC_REF_V     3.3f

// Vehicle Parameters
#define GEARBOX    35.555f
#define WHEEL_BASE 0.17f         // m
#define TRACK_WIDTH 0.12f        // m
#define MAX_WHEEL_VELOCITY 15.0f // rad/s
#define MAX_TURN_RADIUS 10.0     //m
#define MIN_TURN_RADIUS 0.527
#define TIRE_RADIUS 0.04         //m


#endif