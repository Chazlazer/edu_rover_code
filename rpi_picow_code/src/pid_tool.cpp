#include <Arduino.h>
#include <EEPROM.h>

#include "pid_tool.h"
#include "pid_test.h"
#include "wheel_control.h"
#include "shared_state.h"
#include "hardware_configs.h"
#include "software_configs.h"

static const char *W_NAMES[4] = {"LF", "RF", "LB", "RB"};

static WheelGains gains;
static bool gains_from_flash = false;
static bool menu_open = false;

static uint32_t test_seq = 0;      // last test requested
static int test_type = PID_TEST_IDLE;
static float test_value = 0.0f;
static bool waiting = false;       // a test is running; print results when done
static bool sweep_armed = false;   // "sweep" asked once, waiting for "sweep go"

static bool have_suggestion = false;
static float suggest_kv = 0.0f, suggest_ks = 0.0f;
static bool have_step = false;

// ---------------------------------------------------------------------------
// Flash (shares the EEPROM sector with the servo calibration: bytes 256..511)
// ---------------------------------------------------------------------------
#define PID_FLASH_OFFSET 256
#define PID_MAGIC        0x50494431u   // "PID1"
#define PID_VERSION      1

struct StoredPid
{
    uint32_t magic;
    uint32_t version;
    uint32_t size;
    WheelGains gains;
    uint32_t checksum;
};

static uint32_t checksum_of(const StoredPid &s){
    const uint8_t *p = (const uint8_t *)&s;
    uint32_t h = 2166136261u;
    for(size_t i = 0; i < offsetof(StoredPid, checksum); i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

static bool load_from_flash(){
    StoredPid s;
    EEPROM.get(PID_FLASH_OFFSET, s);
    if(s.magic != PID_MAGIC || s.version != PID_VERSION || s.size != sizeof(StoredPid) ||
       s.checksum != checksum_of(s)){
        return false;
    }
    gains = s.gains;
    return true;
}

static bool save_to_flash(){
    StoredPid s;
    memset(&s, 0, sizeof(s));
    s.magic = PID_MAGIC;
    s.version = PID_VERSION;
    s.size = sizeof(StoredPid);
    s.gains = gains;
    s.checksum = checksum_of(s);
    EEPROM.put(PID_FLASH_OFFSET, s);
    return EEPROM.commit();   // briefly pauses the control core (motors are off in the menu)
}

static void publish(){
    PidMenuCmd m = {menu_open, test_seq, test_type, test_value};
    shared_put_pid(m, gains);
}

void pid_tool_init(){
    gains = WHEEL_GAINS_DEFAULT;
    gains_from_flash = load_from_flash();
    publish();
}

bool pid_tool_active(){
    return menu_open;
}

// ---------------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------------
static void print_gains(){
    Serial.println();
    Serial.printf("=== WHEEL SPEED CONTROL ===  (all 4 wheels)   saved gains: %s\n",
                  gains_from_flash ? "flash" : "software_configs.h (nothing saved in flash)");
    Serial.printf("  kp %.3f   ki %.3f   kd %.4f   |   kv %.3f   ks %.1f   |   ilim %.0f\n",
                  gains.kp, gains.ki, gains.kd, gains.kv, gains.ks, gains.i_limit);
    Serial.println("  pwm = ks*sign(target) + kv*target + PID(error);  motor off when target 0 and stopped");
    Serial.println("'help' for commands, 'exit' to leave");
}

static void print_help(){
    Serial.println();
    Serial.println("Wheel speed tuning - LIFT THE WHEELS OFF THE GROUND first:");
    Serial.println("  sweep go        open-loop PWM 0..255 (~10 s): dead zone, top speed, feedforward");
    Serial.println("  apply           use the kv/ks the last sweep suggested");
    Serial.println("  step 8          step to 8 rad/s for 1.5 s, then 0: rise, overshoot, error, PWM");
    Serial.println("  dump            last step as CSV (paste it to plot)");
    Serial.println("  kp 7  ki 10  kd 0  kv 9  ks 20  ilim 120   change a gain (all wheels, live)");
    Serial.println("  stop            abort the running test");
    Serial.println("  show            current gains");
    Serial.println("  save            store the gains in flash (used for driving from then on)");
    Serial.println("  load / reset    reload flash / back to software_configs.h values");
    Serial.println("  exit            leave the menu (rover returns to standby)");
    Serial.printf("Full throttle asks the fastest wheel for %.1f rad/s.\n", 1.0f / TIRE_RADIUS);
}

static void print_config_block(){
    Serial.println("// (optional) defaults for software_configs.h:");
    Serial.printf("#define WHEEL_KP          %.3ff\n", gains.kp);
    Serial.printf("#define WHEEL_KI          %.3ff\n", gains.ki);
    Serial.printf("#define WHEEL_KD          %.4ff\n", gains.kd);
    Serial.printf("#define WHEEL_KV          %.3ff\n", gains.kv);
    Serial.printf("#define WHEEL_KS          %.1ff\n", gains.ks);
    Serial.printf("#define WHEEL_I_LIMIT     %.1ff\n", gains.i_limit);
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------
static void report_step(){
    const PidTestResults &r = pid_test_results;
    float T = r.value;
    float sgn = (T >= 0) ? 1.0f : -1.0f;
    float aT = fabsf(T);
    have_step = true;

    Serial.println();
    Serial.printf("=== STEP %+.1f rad/s ===  (kp %.2f ki %.2f kd %.4f kv %.2f ks %.1f)\n",
                  T, gains.kp, gains.ki, gains.kd, gains.kv, gains.ks);
    Serial.println("Wheel  Rise10-90  Overshoot  Settle(5%)  SteadyErr  SteadyPWM  StopTime  RestPWM");
    for(int w = 0; w < 4; w++){
        int t10 = -1, t90 = -1, last_out = -1;
        float peak = 0.0f, fin = 0.0f, fin_pwm = 0.0f, rest_pwm = 0.0f;
        int nfin = 0, nrest = 0, stop_t = -1;
        for(int i = 0; i < r.n_samples; i++){
            const PidStepSample &s = r.samples[i];
            float v = s.vel[w] * sgn;
            if(s.t_ms < PID_STEP_HOLD_MS){
                if(t10 < 0 && v >= 0.1f * aT) t10 = s.t_ms;
                if(t90 < 0 && v >= 0.9f * aT) t90 = s.t_ms;
                peak = max(peak, v);
                if(fabsf(v - aT) > 0.05f * aT) last_out = s.t_ms;
                if(s.t_ms >= PID_STEP_HOLD_MS - 300){ fin += v; fin_pwm += s.pwm[w] * sgn; nfin++; }
            }else{
                if(stop_t < 0 && fabsf(s.vel[w]) < 0.1f * aT) stop_t = s.t_ms - PID_STEP_HOLD_MS;
                if(s.t_ms >= PID_STEP_HOLD_MS + PID_STEP_REST_MS - 300){ rest_pwm += fabsf(s.pwm[w]); nrest++; }
            }
        }
        if(nfin) { fin /= nfin; fin_pwm /= nfin; }
        if(nrest) rest_pwm /= nrest;

        char rise[12], settle[12], stop[12];
        if(t10 >= 0 && t90 >= 0) snprintf(rise, sizeof(rise), "%d ms", t90 - t10);
        else                     snprintf(rise, sizeof(rise), "never");
        if(last_out < PID_STEP_HOLD_MS - 300) snprintf(settle, sizeof(settle), "%d ms", last_out + 4);
        else                                  snprintf(settle, sizeof(settle), "no");
        if(stop_t >= 0) snprintf(stop, sizeof(stop), "%d ms", stop_t);
        else            snprintf(stop, sizeof(stop), "no");
        float over = aT > 0 ? max(0.0f, (peak - aT) / aT * 100.0f) : 0.0f;
        float err = aT > 0 ? (aT - fin) / aT * 100.0f : 0.0f;
        Serial.printf("%-5s  %9s  %8.0f%%  %10s  %8.1f%%  %9.0f%s  %8s  %7.0f\n",
                      W_NAMES[w], rise, over, settle, err, fin_pwm,
                      fabsf(fin_pwm) > 240 ? "!" : " ", stop, rest_pwm);
    }
    Serial.println("Good: rise ~100-200 ms, overshoot < 10%, settles, error ~0%, RestPWM 0.");
    Serial.println("SteadyPWM with '!' = motor maxed out, that speed is too fast for it. 'dump' for raw data.");
}

static void report_sweep(){
    const PidTestResults &r = pid_test_results;
    Serial.println();
    Serial.println("=== SWEEP (open loop) ===  speed in rad/s at each PWM");
    Serial.println("  PWM      LF      RF      LB      RB");
    for(int i = 0; i < r.n_levels; i++){
        Serial.printf("  %3d  %6.2f  %6.2f  %6.2f  %6.2f\n", r.level_pwm[i],
                      r.level_vel[0][i], r.level_vel[1][i], r.level_vel[2][i], r.level_vel[3][i]);
    }

    // Per wheel: dead zone, highest believable speed, and a straight-line fit
    // pwm = ks + kv * vel over the part where the reading still makes sense.
    // A speed reading that suddenly falls while PWM keeps rising means the
    // encoder stopped counting properly (the motor doesn't slow down with
    // more power), so everything from there on is left out.
    Serial.println();
    Serial.println("Wheel  DeadZone  MaxReading     kv      ks   Reading collapses above");
    float sum_kv = 0, sum_ks = 0, min_good = 1e9f;
    int n_fit = 0;
    bool any_collapse = false;
    for(int w = 0; w < 4; w++){
        int dead = -1, collapse_pwm = -1;
        float best = 0.0f;
        float sx = 0, sy = 0, sxx = 0, sxy = 0;
        int n = 0;
        bool reversed = false;
        for(int i = 0; i < r.n_levels; i++){
            float v = r.level_vel[w][i];
            int p = r.level_pwm[i];
            if(p > 0 && v < -0.5f) reversed = true;
            if(collapse_pwm < 0 && best > 2.0f && v < 0.8f * best){
                collapse_pwm = p;   // reading fell although PWM went up
            }
            if(collapse_pwm >= 0) continue;
            best = max(best, v);
            if(dead < 0 && v > 0.5f) dead = p;
            if(v > 0.5f){
                sx += v; sy += p; sxx += v * v; sxy += v * p; n++;
            }
        }
        if(reversed){
            Serial.printf("%-5s  turns BACKWARDS with positive PWM - motor/encoder polarity (M_POL) mismatch!\n", W_NAMES[w]);
            continue;
        }
        min_good = min(min_good, best);
        char collapse[40] = "-";
        if(collapse_pwm >= 0){
            any_collapse = true;
            snprintf(collapse, sizeof(collapse), "%d PWM (~%.0f rad/s)", collapse_pwm, best);
        }
        if(n >= 3 && (n * sxx - sx * sx) > 1e-6f){
            float kv = (n * sxy - sx * sy) / (n * sxx - sx * sx);
            float ks = max(0.0f, (sy - kv * sx) / n);
            sum_kv += kv; sum_ks += ks; n_fit++;
            Serial.printf("%-5s  %5d PWM  %7.1f     %6.2f  %6.1f   %s\n", W_NAMES[w], dead, best, kv, ks, collapse);
        }else{
            Serial.printf("%-5s  %5d PWM  %7.1f     (not enough good points to fit)   %s\n", W_NAMES[w], dead, best, collapse);
        }
    }

    if(n_fit){
        suggest_kv = sum_kv / n_fit;
        suggest_ks = sum_ks / n_fit;
        have_suggestion = true;
        Serial.printf("Suggested feedforward (average): kv %.2f  ks %.1f   -> type 'apply' to use it\n",
                      suggest_kv, suggest_ks);
    }
    if(any_collapse){
        Serial.println("WARNING: a speed reading collapsed while PWM kept rising. If that wheel was");
        Serial.println("  still spinning fast, its encoder can't keep up at that speed - above it the");
        Serial.println("  speed control sees ~0 and drives the motor flat out.");
    }
    float full = 1.0f / TIRE_RADIUS;
    if(min_good < full){
        Serial.printf("Note: full throttle asks the fastest wheel for %.1f rad/s; the lowest good reading\n", full);
        Serial.printf("  above was %.1f rad/s.\n", min_good);
    }
}

static void dump_step(){
    if(!have_step){
        Serial.println("No step recorded yet - run 'step 8' first");
        return;
    }
    const PidTestResults &r = pid_test_results;
    Serial.println("t_ms,target,LF_vel,RF_vel,LB_vel,RB_vel,LF_pwm,RF_pwm,LB_pwm,RB_pwm");
    for(int i = 0; i < r.n_samples; i++){
        const PidStepSample &s = r.samples[i];
        Serial.printf("%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f\n", s.t_ms, s.target,
                      s.vel[0], s.vel[1], s.vel[2], s.vel[3], s.pwm[0], s.pwm[1], s.pwm[2], s.pwm[3]);
    }
    Serial.println("(end)");
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
static void start_test(int type, float value){
    test_seq++;
    test_type = type;
    test_value = value;
    waiting = (type != PID_TEST_IDLE);
}

static bool set_gain(const char *name, const char *val){
    if(!val) return false;
    float v = atof(val);
    if(!strcasecmp(name, "kp"))        gains.kp = v;
    else if(!strcasecmp(name, "ki"))   gains.ki = v;
    else if(!strcasecmp(name, "kd"))   gains.kd = v;
    else if(!strcasecmp(name, "kv"))   gains.kv = v;
    else if(!strcasecmp(name, "ks"))   gains.ks = v;
    else if(!strcasecmp(name, "ilim")) gains.i_limit = constrain(v, 0.0f, 255.0f);
    else return false;
    return true;
}

void pid_tool_handle(char *cmd){
    char *word = strtok(cmd, " \t");
    if(!word) return;
    char *a1 = strtok(nullptr, " \t");

    if(!menu_open){
        if(!strcasecmp(word, "pid")){
            menu_open = true;
            sweep_armed = false;
            start_test(PID_TEST_IDLE, 0.0f);
            Serial.println();
            Serial.println("=== PID menu open: controller ignored, wheels straight, debug output paused ===");
            print_help();
            print_gains();
        }
        return;
    }

    if(strcasecmp(word, "sweep") != 0) sweep_armed = false;

    if(!strcasecmp(word, "help") || !strcmp(word, "?")){
        print_help();
    }
    else if(!strcasecmp(word, "show") || !strcasecmp(word, "pid")){
        print_gains();
    }
    else if(set_gain(word, a1)){
        Serial.printf("%s = %s  (live)\n", word, a1);
    }
    else if(!strcasecmp(word, "step")){
        float v = a1 ? atof(a1) : 8.0f;
        v = constrain(v, -30.0f, 30.0f);
        if(fabsf(v) < 0.5f){
            Serial.println("Step must be at least 0.5 rad/s");
            return;
        }
        Serial.printf("Step to %+.1f rad/s for %d ms, then 0 for %d ms...\n", v, PID_STEP_HOLD_MS, PID_STEP_REST_MS);
        start_test(PID_TEST_STEP, v);
    }
    else if(!strcasecmp(word, "sweep")){
        if(a1 && !strcasecmp(a1, "go") ){
            Serial.printf("Sweep: PWM 0 -> 255 in steps of %d, %d ms each (~%d s)... ('stop' aborts)\n",
                          PID_SWEEP_STEP, PID_SWEEP_LEVEL_MS, PID_SWEEP_LEVELS * PID_SWEEP_LEVEL_MS / 1000);
            start_test(PID_TEST_SWEEP, 0.0f);
            sweep_armed = false;
        }else{
            Serial.println("The sweep runs every wheel up to FULL speed. Lift the wheels off the ground,");
            Serial.println("then type 'sweep go'.");
            sweep_armed = true;
        }
    }
    else if(!strcasecmp(word, "apply")){
        if(!have_suggestion){
            Serial.println("No suggestion yet - run 'sweep go' first");
            return;
        }
        gains.kv = suggest_kv;
        gains.ks = suggest_ks;
        Serial.printf("Feedforward set: kv %.2f  ks %.1f  (live, 'save' to keep)\n", gains.kv, gains.ks);
        Serial.println("With feedforward doing most of the work, try lowering kp/ki and run 'step 8'.");
    }
    else if(!strcasecmp(word, "dump")){
        dump_step();
    }
    else if(!strcasecmp(word, "stop")){
        start_test(PID_TEST_IDLE, 0.0f);
        Serial.println("Stopped");
    }
    else if(!strcasecmp(word, "save")){
        if(save_to_flash()){
            gains_from_flash = true;
            Serial.println("Gains saved to flash - used for driving from now on, also after power-off.");
        }else{
            Serial.println("Saving to flash FAILED");
        }
        print_config_block();
    }
    else if(!strcasecmp(word, "load")){
        if(load_from_flash()) Serial.println("Gains reloaded from flash");
        else                  Serial.println("Nothing saved in flash");
        print_gains();
    }
    else if(!strcasecmp(word, "reset")){
        gains = WHEEL_GAINS_DEFAULT;
        Serial.println("Gains reset to software_configs.h values (flash unchanged until 'save')");
        print_gains();
    }
    else if(!strcasecmp(word, "exit") || !strcasecmp(word, "quit") || !strcasecmp(word, "q")){
        start_test(PID_TEST_IDLE, 0.0f);
        waiting = false;
        menu_open = false;
        Serial.println("=== PID menu closed - rover in standby, debug output resumed ===");
        Serial.println("(Unsaved gain changes stay until power-off - open 'pid' and 'save' to keep them)");
    }
    else{
        Serial.printf("Unknown command '%s' - type 'help'\n", word);
    }
}

void pid_tool_update(){
    if(waiting && pid_test_done_seq() == test_seq){
        waiting = false;
        __sync_synchronize();
        if(test_type == PID_TEST_STEP)  report_step();
        if(test_type == PID_TEST_SWEEP) report_sweep();
        test_type = PID_TEST_IDLE;
    }
    publish();
}
