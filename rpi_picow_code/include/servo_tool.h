#ifndef SERVO_TOOL_H
#define SERVO_TOOL_H

// Serial servo calibration menu (runs on core 0), in the spirit of
// QGroundControl's servo setup. Type "cal" in the serial monitor to open it.
//
// While it's open the controller is ignored, the drive motors are off, the
// regular debug output is paused, and you choose the pose yourself:
//
//   mode ack|dack|side|spin|park   put the wheels in that mode's pose
//   steer 10                       steering angle (ack, dack, side), to check us/deg
//   LF 1500                        set LF's pulse for the CURRENT pose
//   LF +10 / LF -10                nudge it
//   LF trim|side|spin|park 1500    set a specific pose's pulse
//   LF min 900 / LF max 2200       pulse range LF is never driven outside of
//   LF rate 11.5 / LF rate auto    us per degree ("auto" = from trim + side)
//   raw LF 1500 / raw off          hold LF at a raw pulse, ignoring everything
//   show                           redraw the table
//   save                           store in flash (loaded at every power-up)
//                                  and print the #defines for software_configs.h
//   load                           undo unsaved changes (reload from flash)
//   reset                          back to the software_configs.h values
//   erase                          clear the flash copy
//   exit                           leave (the rover returns to standby)
//
// Ackerman and double Ackerman share the TRIM (straight) pulse. Changes take
// effect immediately; "save" keeps them in flash. At boot the flash copy is
// used if there is one, otherwise the values in software_configs.h.

void servo_tool_init();       // call first thing in setup(): loads the calibration
bool servo_tool_cal_from_flash();
void servo_tool_handle(char *line);   // a line typed in the serial monitor (console.h)
void servo_tool_update();     // call every loop on core 0
bool servo_tool_active();     // menu is open (keep other serial output quiet)

#endif
