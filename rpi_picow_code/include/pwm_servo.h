#ifndef PWM_SERVO_H
#define PWM_SERVO_H

#include <Arduino.h>

// Servo driver using the RP2040's hardware PWM instead of PIO.
// The Arduino Servo library uses one PIO state machine per servo, but the
// encoders use all of pio0 and the Wi-Fi chip uses part of pio1, so there
// aren't enough left for 4 servos. Hardware PWM has no such limit.
//
// Same calls as the Servo library: attach(pin, min_us, max_us), writeMicroseconds(us).
// Note: the two pins of a PWM slice (e.g. GPIO 0/1, 12/13) share one frequency;
// that's fine here because every servo runs at 50 Hz.
class PwmServo{
  public:
    void attach(int pin, int min_us = 544, int max_us = 2400);
    void writeMicroseconds(int us);

  private:
    int m_pin = -1;
    int m_min_us = 544;
    int m_max_us = 2400;
};

#endif
