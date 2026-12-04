#ifndef PID_TOOL_H
#define PID_TOOL_H

// Serial wheel speed tuning menu (runs on core 0). Type "pid" in the serial
// monitor to open it. LIFT THE WHEELS OFF THE GROUND for the tests.
//
// While it's open the controller is ignored, the wheels point straight, and
// the motors only run the tests you start:
//
//   sweep go          open loop PWM 0..255: measures dead zone, top speed and
//                     suggests feedforward (kv, ks)
//   apply             use the feedforward the last sweep suggested
//   step 8            closed loop step to 8 rad/s and back: rise time,
//                     overshoot, steady-state error, PWM, per wheel
//   dump              print the last step as CSV (for plotting)
//   kp 7 / ki 10 / kd 0 / kv 9 / ks 20 / ilim 120     change a gain (all wheels)
//   stop              abort a test
//   show              current gains
//   save / load / reset / exit
//
// "save" stores the gains in flash; they're used for driving from then on.

void pid_tool_init();                 // after servo_tool_init() (shared flash)
void pid_tool_handle(char *line);     // a line typed in the serial monitor (console.h)
void pid_tool_update();               // every loop on core 0
bool pid_tool_active();               // menu is open

#endif
