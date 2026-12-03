#ifndef DRIVE_INPUT_H
#define DRIVE_INPUT_H

#include "commands.h"

// Racing-game style controls (Forza / GTA):
//   RT          = gas
//   LT          = brake while moving forward, reverse once stopped
//   (and RT brakes while reversing, then drives forward once stopped)
//   Left stick X = steering angle, passed to whichever mode is active
//                  (Ackerman, double Ackerman, ...)

// Speed command in [-1, 1] (+ = forward). Call once per loop.
float drive_speed_cmd(const Commands &cmd, bool link_ok);

// Steering command in degrees [-MAX_STEER_DEG, MAX_STEER_DEG].
float drive_steering_cmd(const Commands &cmd);

#endif
