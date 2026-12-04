#include "Arduino.h"
#include "imu.h"

MPU9250 mpu;

// Returns false if the IMU doesn't answer. The rover still drives without it
// (nothing uses the IMU yet), so don't hang here like before.
bool init_mpu(){
    return mpu.setup(0x68, MPU9250Setting(), Wire1);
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