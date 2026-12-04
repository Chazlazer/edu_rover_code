#include <Arduino.h>

#include "console.h"
#include "servo_tool.h"
#include "pid_tool.h"

static char line[64];
static int line_len = 0;

bool console_menu_open(){
    return servo_tool_active() || pid_tool_active();
}

static void dispatch(char *text){
    if(servo_tool_active()){ servo_tool_handle(text); return; }
    if(pid_tool_active())  { pid_tool_handle(text);   return; }

    // No menu open: look at the first word only
    char first[8] = {0};
    sscanf(text, "%7s", first);
    if(!strcasecmp(first, "cal"))      servo_tool_handle(text);
    else if(!strcasecmp(first, "pid")) pid_tool_handle(text);
    else Serial.println("Type 'cal' (servo calibration) or 'pid' (wheel speed tuning)");
}

void console_update(){
    while(Serial.available()){
        char ch = Serial.read();
        if(ch == '\r' || ch == '\n'){
            if(line_len > 0){
                line[line_len] = '\0';
                dispatch(line);
                line_len = 0;
            }
        }else if(line_len < (int)sizeof(line) - 1){
            line[line_len++] = ch;
        }
    }
}
