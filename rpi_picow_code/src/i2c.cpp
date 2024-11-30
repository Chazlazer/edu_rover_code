#include "i2c.h"
#include "hardware_configs.h"
#include "Arduino.h"

void init_i2c_bus(){
  Wire.setSCL(I2C0_SCL);
  Wire.setSDA(I2C0_SDA);
  Wire.begin();
  Wire1.setSCL(I2C1_SCL);
  Wire1.setSDA(I2C1_SDA);
  Wire1.begin();
}
