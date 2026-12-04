#ifndef CONSOLE_H
#define CONSOLE_H

// Serial monitor input (core 0). Reads typed lines and hands them to whichever
// menu is open:
//   cal   servo calibration menu (servo_tool.h)
//   pid   wheel speed tuning menu (pid_tool.h)
void console_update();

// True while any menu is open (keep the regular debug output quiet)
bool console_menu_open();

#endif
