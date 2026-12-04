#ifndef BATTERY_H
#define BATTERY_H

#include <Arduino.h>

// 2S LiPo voltage, read through the R6 (100k) / R7 (1k) divider on GP28 (ADC2).
// Readings are averaged and smoothed because the divider gives the ADC only a
// small signal, and the voltage sags while the motors pull current.

void battery_init();

// Call once per loop (cheap; samples the ADC each call)
void battery_update();

float battery_voltage();   // smoothed pack voltage, volts
float battery_percent();   // 0-100, estimated from the voltage
bool battery_low();        // below BATTERY_LOW_V

#endif
