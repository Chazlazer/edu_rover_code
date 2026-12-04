#include "i2c.h"
#include "hardware_configs.h"
#include "Arduino.h"

void init_i2c_bus(){
  Wire.setSCL(I2C0_SCL);
  Wire.setSDA(I2C0_SDA);
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);   // motor driver (ATtiny826)
  // Default timeout is 1 s per transfer: a dead motor driver froze the control
  // loop for 4 s (4 writes). Give up quickly instead.
  Wire.setTimeout(I2C_TIMEOUT_MS);
  Wire1.setSCL(I2C1_SCL);
  Wire1.setSDA(I2C1_SDA);
  Wire1.begin();
  Wire1.setClock(IMU_I2C_CLOCK_HZ);  // MPU9250 (own bus, can always run fast)
  Wire1.setTimeout(I2C_TIMEOUT_MS);
}

bool i2c_device_present(TwoWire &bus, uint8_t addr){
  bus.beginTransmission(addr);
  return bus.endTransmission() == 0;
}
