#include <pico/mutex.h>

#include "shared_state.h"
#include "software_configs.h"

auto_init_mutex(shared_mtx);

static Commands in_cmd;
static bool in_link_ok = false;
static float in_bat_pct = 0.0f;
static uint32_t in_stamp_ms = 0;
static bool in_valid = false;

static TelemetryData tel_snapshot;
static bool tel_valid = false;

void shared_put_input(const Commands &cmd, bool link_ok, float bat_pct){
    mutex_enter_blocking(&shared_mtx);
    in_cmd = cmd;
    in_link_ok = link_ok;
    in_bat_pct = bat_pct;
    in_stamp_ms = millis();
    in_valid = true;
    mutex_exit(&shared_mtx);
}

void shared_get_input(Commands &cmd, bool &link_ok, float &bat_pct){
    mutex_enter_blocking(&shared_mtx);
    bool fresh = in_valid && (millis() - in_stamp_ms) < LINK_TIMEOUT_MS;
    cmd = fresh ? in_cmd : Commands();
    link_ok = fresh && in_link_ok;
    bat_pct = in_bat_pct;
    mutex_exit(&shared_mtx);
}

void shared_put_telemetry(const TelemetryData &d){
    mutex_enter_blocking(&shared_mtx);
    tel_snapshot = d;
    tel_valid = true;
    mutex_exit(&shared_mtx);
}

bool shared_get_telemetry(TelemetryData &d){
    mutex_enter_blocking(&shared_mtx);
    bool ok = tel_valid;
    if(ok) d = tel_snapshot;
    mutex_exit(&shared_mtx);
    return ok;
}

static CalMenuCmd servo_menu = {false, 4, 0.0f, {0, 0, 0, 0}};
static ServoCal servo_cal[WHEEL_COUNT];
static bool servo_valid = false;

void shared_put_servo(const CalMenuCmd &menu, const ServoCal cal[WHEEL_COUNT]){
    mutex_enter_blocking(&shared_mtx);
    servo_menu = menu;
    for(int w = 0; w < WHEEL_COUNT; w++) servo_cal[w] = cal[w];
    servo_valid = true;
    mutex_exit(&shared_mtx);
}

bool shared_get_servo(CalMenuCmd &menu, ServoCal cal[WHEEL_COUNT]){
    mutex_enter_blocking(&shared_mtx);
    bool ok = servo_valid;
    if(ok){
        menu = servo_menu;
        for(int w = 0; w < WHEEL_COUNT; w++) cal[w] = servo_cal[w];
    }
    mutex_exit(&shared_mtx);
    return ok;
}

static PidMenuCmd pid_menu = {false, 0, 0, 0.0f};
static WheelGains pid_gains;
static bool pid_valid = false;

void shared_put_pid(const PidMenuCmd &menu, const WheelGains &gains){
    mutex_enter_blocking(&shared_mtx);
    pid_menu = menu;
    pid_gains = gains;
    pid_valid = true;
    mutex_exit(&shared_mtx);
}

bool shared_get_pid(PidMenuCmd &menu, WheelGains &gains){
    mutex_enter_blocking(&shared_mtx);
    bool ok = pid_valid;
    if(ok){
        menu = pid_menu;
        gains = pid_gains;
    }
    mutex_exit(&shared_mtx);
    return ok;
}
