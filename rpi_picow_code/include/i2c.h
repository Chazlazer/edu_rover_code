#ifndef I2C_H
#define I2C_H

#include <Arduino.h>
#include <Wire.h>

void init_i2c_bus();

// True if a device ACKs at addr (empty write)
bool i2c_device_present(TwoWire &bus, uint8_t addr);

#endif