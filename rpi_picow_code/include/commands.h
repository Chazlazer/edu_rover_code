#ifndef COMMANDS_H
#define COMMANDS_H

#include <Arduino.h>

// Controller input, filled from the 14-byte packet sent by ally_controller.py
// (same layout the NRF24 transmitter used):
//   bytes 0-7  : buttons A, B, X, Y, L, R, WL, WR   (0 or 1)
//   bytes 8-11 : sticks LX, LY, RX, RY             (0-255, 127 = centred)
//   bytes 12-13: triggers L, R                      (0-255, 0 = released)
#define COMMANDS_PACKET_SIZE 14
#define STICK_CENTER 127

struct Commands
{
    bool BUTTON_A = 0;
    bool BUTTON_B = 0;
    bool BUTTON_X = 0;
    bool BUTTON_Y = 0;
    bool BUTTON_L = 0;
    bool BUTTON_R = 0;
    bool BUTTON_WL = 0;
    bool BUTTON_WR = 0;
    byte JOYSTICK_L_X = STICK_CENTER;
    byte JOYSTICK_L_Y = STICK_CENTER;
    byte JOYSTICK_R_X = STICK_CENTER;
    byte JOYSTICK_R_Y = STICK_CENTER;
    byte TRIGGER_L = 0;
    byte TRIGGER_R = 0;
};

#endif
