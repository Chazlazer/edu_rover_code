#include <Arduino.h>
#include <EEPROM.h>

#include "servo_tool.h"
#include "steering.h"
#include "controller.h"
#include "shared_state.h"
#include "telemetry.h"
#include "software_configs.h"

static ServoCal cal[WHEEL_COUNT];
static bool menu_open = false;
static int menu_mode = STANDBY;
static float menu_steer = 0.0f;
static int hold_us[WHEEL_COUNT] = {0, 0, 0, 0};   // "set"/"raw" pulse per wheel, 0 = follow pose
static bool hold_raw[WHEEL_COUNT] = {false, false, false, false};

static bool any_held(){
    for(int w = 0; w < WHEEL_COUNT; w++) if(hold_us[w]) return true;
    return false;
}

static void release_all(){
    for(int w = 0; w < WHEEL_COUNT; w++){ hold_us[w] = 0; hold_raw[w] = false; }
}
static uint32_t table_due_ms = 0;   // redraw the table at this time (0 = no)

static char line[64];
static int line_len = 0;
static bool cal_from_flash = false;

// ---------------------------------------------------------------------------
// Flash storage (EEPROM emulation: one flash sector, copied to RAM at begin)
// ---------------------------------------------------------------------------
#define CAL_MAGIC   0x52435331u   // "RCS1"
#define CAL_VERSION 1             // bump if ServoCal changes layout

struct StoredCal
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    ServoCal cal[WHEEL_COUNT];
    uint32_t checksum;
};

static uint32_t checksum_of(const StoredCal &s){
    // FNV-1a over everything before the checksum field
    const uint8_t *p = (const uint8_t *)&s;
    uint32_t h = 2166136261u;
    for(size_t i = 0; i < offsetof(StoredCal, checksum); i++){
        h = (h ^ p[i]) * 16777619u;
    }
    return h;
}

static bool load_from_flash(){
    StoredCal s;
    EEPROM.get(0, s);
    if(s.magic != CAL_MAGIC || s.version != CAL_VERSION || s.size != sizeof(StoredCal) ||
       s.checksum != checksum_of(s)){
        return false;
    }
    for(int w = 0; w < WHEEL_COUNT; w++) cal[w] = s.cal[w];
    return true;
}

static bool save_to_flash(){
    StoredCal s;
    memset(&s, 0, sizeof(s));
    s.magic = CAL_MAGIC;
    s.version = CAL_VERSION;
    s.size = sizeof(StoredCal);
    for(int w = 0; w < WHEEL_COUNT; w++) s.cal[w] = cal[w];
    s.checksum = checksum_of(s);
    EEPROM.put(0, s);
    // Briefly pauses the control core while the flash sector is rewritten
    return EEPROM.commit();
}

static bool erase_flash(){
    StoredCal s;
    memset(&s, 0xFF, sizeof(s));
    EEPROM.put(0, s);
    return EEPROM.commit();
}

static void load_defaults(){
    for(int w = 0; w < WHEEL_COUNT; w++) cal[w] = SERVO_CAL_DEFAULT[w];
}

static void publish();

void servo_tool_init(){
    EEPROM.begin(256);
    load_defaults();
    cal_from_flash = load_from_flash();
    publish();   // hand the calibration to the control core right away
}

bool servo_tool_cal_from_flash(){
    return cal_from_flash;
}

bool servo_tool_active(){
    return menu_open;
}

// ---------------------------------------------------------------------------
// Names
// ---------------------------------------------------------------------------
static const char *mode_label(int mode){
    switch(mode){
        case SPIN:            return "SPIN";
        case ACKERMAN:        return "ACKERMAN";
        case DOUBLE_ACKERMAN: return "DOUBLE ACKERMAN";
        case SIDE:            return "SIDE";
        case STANDBY:         return "PARK (standby)";
        default:              return "?";
    }
}

static int mode_from_name(const char *s){
    if(!strcasecmp(s, "ack")  || !strcasecmp(s, "ackerman"))                          return ACKERMAN;
    if(!strcasecmp(s, "dack") || !strcasecmp(s, "double") || !strcasecmp(s, "dackerman")) return DOUBLE_ACKERMAN;
    if(!strcasecmp(s, "side"))                                                          return SIDE;
    if(!strcasecmp(s, "spin"))                                                          return SPIN;
    if(!strcasecmp(s, "park") || !strcasecmp(s, "standby"))                            return STANDBY;
    return -1;
}

static int pose_from_name(const char *s){
    for(int p = 0; p < POSE_COUNT; p++){
        if(!strcasecmp(s, pose_name(p))) return p;
    }
    return -1;
}

static bool mode_steers(int mode){
    return mode == ACKERMAN || mode == DOUBLE_ACKERMAN || mode == SIDE;
}

// ---------------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------------
static void print_table(){
    int pose = pose_for_mode(menu_mode);
    TelemetryData t;
    bool have = shared_get_telemetry(t);

    Serial.println();
    Serial.printf("=== SERVO CALIBRATION ===  mode: %s   editing: %s   steer: %+.1f deg   motors: OFF\n",
                  mode_label(menu_mode), pose_name(pose), menu_steer);
    Serial.println("Wheel   Min    Max    Trim    Side    Spin    Park    us/deg   Output now");
    for(int w = 0; w < WHEEL_COUNT; w++){
        const ServoCal &c = cal[w];
        char cells[POSE_COUNT][10];
        for(int p = 0; p < POSE_COUNT; p++){
            // [brackets] = the value "LF 1500" / "LF +10" changes in this mode
            snprintf(cells[p], sizeof(cells[p]), p == pose ? "[%4d]" : " %4d ", c.pose_us[p]);
        }
        char out[40] = "-";
        if(have && t.wheel[w].servo_us > 0){
            snprintf(out, sizeof(out), "%4d us %+6.1f deg%s", t.wheel[w].servo_us, t.wheel[w].steer_deg,
                     hold_us[w] ? (hold_raw[w] ? "  HELD (raw)" : "  HELD") : "");
        }
        Serial.printf("%-6s %5d  %5d  %s  %s  %s  %s  %7.2f   %s\n",
                      wheel_name(w), c.min_us, c.max_us,
                      cells[POSE_STRAIGHT], cells[POSE_SIDE], cells[POSE_SPIN], cells[POSE_PARK],
                      c.us_per_deg, out);
    }
    Serial.printf("Saved calibration: %s.  'help' for commands, 'exit' to leave\n",
                  cal_from_flash ? "flash" : "software_configs.h (nothing saved in flash)");
}

static void print_help(){
    Serial.println();
    Serial.println("Servo calibration commands (wheels: LF RF LB RB):");
    Serial.println("  mode ack|dack|side|spin|park   put the wheels in that mode's pose");
    Serial.println("  steer 10                       steering angle in ack/dack/side (check us/deg)");
    Serial.println("  LF 1500                        set LF's pulse for the pose being edited [ ]");
    Serial.println("  LF +10  /  LF -10              nudge it");
    Serial.println("  LF trim|side|spin|park 1500    set a specific pose's pulse");
    Serial.println("  LF min 900  /  LF max 2200     LF is never driven outside this range");
    Serial.println("  LF rate 11.5  /  LF rate auto  us per degree (auto = from trim and side)");
    Serial.println("  LF set 1900  /  LF set off     move LF to a pulse (kept inside its min/max) / release");
    Serial.println("  raw LF 1900                    same, but ignores min/max (500-2500) - careful");
    Serial.println("  release                        release all held wheels (also on 'mode')");
    Serial.println("  show    redraw the table");
    Serial.println("  save    store in flash (loads at every power-up) + print #defines");
    Serial.println("  load    undo unsaved changes (reload from flash)");
    Serial.println("  reset   back to the values in software_configs.h (flash unchanged until save)");
    Serial.println("  erase   clear the flash copy, use software_configs.h from now on");
    Serial.println("  exit    leave the menu (rover returns to standby)");
    Serial.println("Ackerman and double Ackerman share TRIM. +deg = wheel turned left.");
}

static void print_save(){
    Serial.println();
    Serial.println("// ---- paste into software_configs.h (replaces the WHEEL_xx_*_US block) ----");
    for(int w = 0; w < WHEEL_COUNT; w++){
        const char *n = wheel_name(w);
        const ServoCal &c = cal[w];
        Serial.printf("#define WHEEL_%s_MIN_US     %d\n", n, c.min_us);
        Serial.printf("#define WHEEL_%s_MAX_US     %d\n", n, c.max_us);
        Serial.printf("#define WHEEL_%s_TRIM_US    %d\n", n, c.pose_us[POSE_STRAIGHT]);
        Serial.printf("#define WHEEL_%s_SIDE_US    %d\n", n, c.pose_us[POSE_SIDE]);
        Serial.printf("#define WHEEL_%s_SPIN_US    %d\n", n, c.pose_us[POSE_SPIN]);
        Serial.printf("#define WHEEL_%s_PARK_US    %d\n", n, c.pose_us[POSE_PARK]);
        Serial.printf("#define WHEEL_%s_US_PER_DEG %.3ff\n", n, c.us_per_deg);
        Serial.println();
    }
    Serial.println("// ---- end ----");
}

static void redraw_soon(){
    // Give the control core a moment to apply the change so "Output now" is fresh
    table_due_ms = millis() + 150;
    if(table_due_ms == 0) table_due_ms = 1;
}

static void warn_range(int w, int us){
    if(us < cal[w].min_us || us > cal[w].max_us){
        Serial.printf("Note: %d us is outside %s's min/max (%d..%d), so the servo is held at the limit\n",
                      us, wheel_name(w), cal[w].min_us, cal[w].max_us);
    }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
static void wheel_command(int w, char *a1, char *a2){
    ServoCal &c = cal[w];
    int pose = pose_for_mode(menu_mode);

    if(!a1){
        Serial.println("Usage: LF 1500 | LF +10 | LF set 1900 | LF trim 1500 | LF min 900 | LF rate auto");
        return;
    }

    // "LF +10" / "LF -10": nudge the pose being edited
    if((a1[0] == '+' || a1[0] == '-') && !a2){
        int step = atoi(a1);
        if(step == 0) step = (a1[0] == '+') ? 5 : -5;
        c.pose_us[pose] += step;
        Serial.printf("%s %s = %d us\n", wheel_name(w), pose_name(pose), c.pose_us[pose]);
        warn_range(w, c.pose_us[pose]);
        redraw_soon();
        return;
    }

    // "LF 1500": set the pose being edited
    if(isdigit((unsigned char)a1[0]) && !a2){
        c.pose_us[pose] = atoi(a1);
        Serial.printf("%s %s = %d us\n", wheel_name(w), pose_name(pose), c.pose_us[pose]);
        warn_range(w, c.pose_us[pose]);
        redraw_soon();
        return;
    }

    if(!a2){
        Serial.printf("'%s %s' needs a value\n", wheel_name(w), a1);
        return;
    }

    if(!strcasecmp(a1, "set")){
        if(!strcasecmp(a2, "off")){
            hold_us[w] = 0;
            hold_raw[w] = false;
            Serial.printf("%s released (back to its %s pulse)\n", wheel_name(w), pose_name(pose));
        }else{
            int want = atoi(a2);
            int us = constrain(want, c.min_us, c.max_us);
            hold_us[w] = us;
            hold_raw[w] = false;
            if(us != want){
                Serial.printf("%s set to %d us (limited by its min/max %d..%d; use 'raw' to go past)\n",
                              wheel_name(w), us, c.min_us, c.max_us);
            }else{
                Serial.printf("%s set to %d us\n", wheel_name(w), us);
            }
        }
        redraw_soon();
        return;
    }

    int p = pose_from_name(a1);
    if(p >= 0){
        c.pose_us[p] = atoi(a2);
        Serial.printf("%s %s = %d us\n", wheel_name(w), pose_name(p), c.pose_us[p]);
        warn_range(w, c.pose_us[p]);
    }
    else if(!strcasecmp(a1, "min") || !strcasecmp(a1, "max")){
        int v = constrain(atoi(a2), SERVO_TEST_MIN_US, SERVO_TEST_MAX_US);
        int lo = !strcasecmp(a1, "min") ? v : c.min_us;
        int hi = !strcasecmp(a1, "max") ? v : c.max_us;
        if(lo >= hi){
            Serial.println("Min must be below max - not changed");
            return;
        }
        c.min_us = lo;
        c.max_us = hi;
        Serial.printf("%s range = %d..%d us\n", wheel_name(w), lo, hi);
    }
    else if(!strcasecmp(a1, "rate")){
        float r;
        if(!strcasecmp(a2, "auto")){
            // From the two poses 90 deg apart: straight and sideways
            float side_deg = pose_angle_deg(w, POSE_SIDE);
            r = (c.pose_us[POSE_SIDE] - c.pose_us[POSE_STRAIGHT]) / side_deg;
        }else{
            r = atof(a2);
        }
        if(fabsf(r) < 0.5f){
            Serial.println("us/deg must be at least 0.5 (or -0.5) - not changed");
            return;
        }
        c.us_per_deg = r;
        Serial.printf("%s us/deg = %.2f\n", wheel_name(w), r);
    }
    else{
        Serial.printf("Unknown setting '%s' - use trim side spin park min max rate\n", a1);
        return;
    }
    redraw_soon();
}

static void handle(char *cmd){
    char *word = strtok(cmd, " \t");
    if(!word) return;
    char *a1 = strtok(nullptr, " \t");
    char *a2 = strtok(nullptr, " \t");

    if(!menu_open){
        if(!strcasecmp(word, "cal")){
            menu_open = true;
            menu_mode = STANDBY;
            menu_steer = 0.0f;
            release_all();
            Serial.println();
            Serial.println("=== Calibration menu open: controller ignored, motors off, debug output paused ===");
            print_help();
            redraw_soon();
        }else{
            Serial.println("Type 'cal' to open the servo calibration menu");
        }
        return;
    }

    int w = wheel_from_name(word);
    if(w >= 0){
        wheel_command(w, a1, a2);
    }
    else if(!strcasecmp(word, "help") || !strcmp(word, "?")){
        print_help();
    }
    else if(!strcasecmp(word, "show") || !strcasecmp(word, "cal")){
        print_table();
    }
    else if(!strcasecmp(word, "mode")){
        int m = a1 ? mode_from_name(a1) : -1;
        if(m < 0){
            Serial.println("Usage: mode ack|dack|side|spin|park");
            return;
        }
        menu_mode = m;
        menu_steer = 0.0f;
        if(any_held()){
            release_all();
            Serial.println("Held wheels released for the mode change");
        }
        redraw_soon();
    }
    else if(!strcasecmp(word, "steer")){
        if(!a1){
            Serial.println("Usage: steer 10   (degrees, + = left)");
            return;
        }
        if(!mode_steers(menu_mode)){
            Serial.println("Steering only applies in ack, dack and side modes");
            return;
        }
        menu_steer = constrain(atof(a1), -45.0f, 45.0f);
        redraw_soon();
    }
    else if(!strcasecmp(word, "raw")){
        if(a1 && !strcasecmp(a1, "off")){
            release_all();
            Serial.println("All wheels released");
        }else{
            int rw = a1 ? wheel_from_name(a1) : -1;
            if(rw < 0 || !a2){
                Serial.println("Usage: raw LF 1900   (ignores min/max)   /   release");
                return;
            }
            hold_us[rw] = constrain(atoi(a2), SERVO_TEST_MIN_US, SERVO_TEST_MAX_US);
            hold_raw[rw] = true;
            Serial.printf("%s held at %d us (raw, min/max ignored)\n", wheel_name(rw), hold_us[rw]);
        }
        redraw_soon();
    }
    else if(!strcasecmp(word, "release")){
        release_all();
        Serial.println("All wheels released");
        redraw_soon();
    }
    else if(!strcasecmp(word, "save")){
        if(save_to_flash()){
            cal_from_flash = true;
            Serial.println("Saved to flash - these values load automatically at every power-up.");
        }else{
            Serial.println("Saving to flash FAILED");
        }
        Serial.println("(Optional) to also make them the defaults in the code:");
        print_save();
    }
    else if(!strcasecmp(word, "reset")){
        load_defaults();
        Serial.println("Values reset to software_configs.h (flash unchanged - 'save' to store them, 'erase' to clear flash)");
        redraw_soon();
    }
    else if(!strcasecmp(word, "erase")){
        if(erase_flash()){
            cal_from_flash = false;
            load_defaults();
            Serial.println("Flash calibration erased - using software_configs.h values from now on");
        }else{
            Serial.println("Erasing flash FAILED");
        }
        redraw_soon();
    }
    else if(!strcasecmp(word, "load")){
        if(load_from_flash()){
            Serial.println("Values reloaded from flash (undoes unsaved changes)");
        }else{
            Serial.println("Nothing saved in flash");
        }
        redraw_soon();
    }
    else if(!strcasecmp(word, "exit") || !strcasecmp(word, "quit") || !strcasecmp(word, "q")){
        menu_open = false;
        release_all();
        table_due_ms = 0;
        Serial.println("=== Calibration menu closed - rover in standby, debug output resumed ===");
        Serial.println("(Unsaved changes stay until power-off - open 'cal' and type 'save' to keep them)");
    }
    else{
        Serial.printf("Unknown command '%s' - type 'help'\n", word);
    }
}

void servo_tool_update(){
    while(Serial.available()){
        char ch = Serial.read();
        if(ch == '\r' || ch == '\n'){
            if(line_len > 0){
                line[line_len] = '\0';
                handle(line);
                line_len = 0;
            }
        }else if(line_len < (int)sizeof(line) - 1){
            line[line_len++] = ch;
        }
    }

    if(table_due_ms && (int32_t)(millis() - table_due_ms) >= 0){
        table_due_ms = 0;
        if(menu_open) print_table();
    }

    publish();
}

static void publish(){
    CalMenuCmd m = {menu_open, menu_mode, menu_steer, {0, 0, 0, 0}};
    if(menu_open){
        for(int w = 0; w < WHEEL_COUNT; w++) m.hold_us[w] = hold_us[w];
    }
    shared_put_servo(m, cal);
}
