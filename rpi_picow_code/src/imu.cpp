#include "Arduino.h"
#include "imu.h"

MPU9250 mpu;

void init_mpu(){
        if (!mpu.setup(0x68, MPU9250Setting(), Wire1)) {  // change to your own address
        // Might delete Later, Serial seems unnessessary
        while (1) {
            Serial.println("MPU connection failed. Please check your connection with `connection_check` example.");
            delay(5000);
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


// <------- Example Timing -------->
// void print_roll_pitch_yaw();

// void loop() {
//     if (mpu.update()) {
//         static uint32_t prev_ms = millis();
//         if (millis() > prev_ms + 25) {
//             print_roll_pitch_yaw();
//             prev_ms = millis();
//         }
//     }
// }