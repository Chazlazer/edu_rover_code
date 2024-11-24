#include "MPU9250.h"
#include <Arduino.h>

MPU9250 mpu;
#define I2C1_SCL 27
#define I2C1_SDA 26

void print_roll_pitch_yaw();

void setup() {
    Serial.begin(115200);
    Wire1.setSCL(I2C1_SCL);
    Wire1.setSDA(I2C1_SDA);
    Wire1.begin();
    delay(2000);

    if (!mpu.setup(0x68, MPU9250Setting(), Wire1)) {  // change to your own address
        while (1) {
            Serial.println("MPU connection failed. Please check your connection with `connection_check` example.");
            delay(5000);
        }
    }
}

void loop() {
    if (mpu.update()) {
        static uint32_t prev_ms = millis();
        if (millis() > prev_ms + 25) {
            print_roll_pitch_yaw();
            prev_ms = millis();
        }
    }
}

void print_roll_pitch_yaw() {
    Serial.print("Qx, Qy, Qz, Qw: ");
    Serial.print(mpu.getQuaternionX() , 2);
    Serial.print(", ");
    Serial.print(mpu.getQuaternionY(), 2);
    Serial.print(", ");
    Serial.print(mpu.getQuaternionZ(), 2);
    Serial.print(", ");
    Serial.println(mpu.getQuaternionW(), 2);
}