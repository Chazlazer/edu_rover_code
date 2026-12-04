#include "pid_test.h"

PidTestResults pid_test_results;

static volatile uint32_t done_seq = 0;
static uint32_t running_seq = 0;
static int running_type = PID_TEST_IDLE;
static float running_value = 0.0f;
static bool started = false;
static uint32_t start_ms = 0;

// sweep accumulation
static float acc_vel[4];
static int acc_n = 0;
static int acc_level = -1;

uint32_t pid_test_done_seq(){
    return done_seq;
}

static void finish(){
    running_type = PID_TEST_IDLE;
    __sync_synchronize();          // results written before done is published
    done_seq = running_seq;
}

static void idle(const float vel[4], WheelSpeedController wc[4], float target[4], float pwm[4]){
    for(int w = 0; w < 4; w++){
        target[w] = 0.0f;
        pwm[w] = wc[w].update(0.0f, vel[w]);   // brakes to a stop, then off
    }
}

void pid_test_update(uint32_t seq, int type, float value, bool steering_busy,
                     const float vel[4], WheelSpeedController wc[4],
                     float target[4], float pwm[4]){
    // New request
    if(seq != running_seq){
        running_seq = seq;
        running_type = type;
        running_value = value;
        started = false;
        if(type == PID_TEST_IDLE){
            done_seq = seq;   // "stop": nothing to record
        }
    }

    if(running_type == PID_TEST_IDLE){
        idle(vel, wc, target, pwm);
        return;
    }

    // Wait for the wheels to point straight before starting
    if(!started){
        if(steering_busy){
            idle(vel, wc, target, pwm);
            return;
        }
        started = true;
        start_ms = millis();
        for(int w = 0; w < 4; w++) wc[w].reset();
        pid_test_results.type = running_type;
        pid_test_results.value = running_value;
        pid_test_results.n_samples = 0;
        pid_test_results.n_levels = 0;
        acc_level = -1;
    }

    uint32_t t = millis() - start_ms;

    if(running_type == PID_TEST_STEP){
        float tgt = (t < PID_STEP_HOLD_MS) ? running_value : 0.0f;
        for(int w = 0; w < 4; w++){
            target[w] = tgt;
            pwm[w] = wc[w].update(tgt, vel[w]);
        }
        PidTestResults &r = pid_test_results;
        if(r.n_samples < PID_STEP_SAMPLES){
            PidStepSample &s = r.samples[r.n_samples++];
            s.t_ms = t;
            s.target = tgt;
            for(int w = 0; w < 4; w++){ s.vel[w] = vel[w]; s.pwm[w] = pwm[w]; }
        }
        if(t >= PID_STEP_HOLD_MS + PID_STEP_REST_MS) finish();
        return;
    }

    if(running_type == PID_TEST_SWEEP){
        int level = t / PID_SWEEP_LEVEL_MS;
        PidTestResults &r = pid_test_results;
        if(level >= PID_SWEEP_LEVELS){
            // Done: record the last level, then let the wheels spin down
            if(acc_level >= 0 && acc_n > 0 && r.n_levels <= acc_level){
                r.level_pwm[acc_level] = acc_level * PID_SWEEP_STEP;
                for(int w = 0; w < 4; w++) r.level_vel[w][acc_level] = acc_vel[w] / acc_n;
                r.n_levels = acc_level + 1;
            }
            for(int w = 0; w < 4; w++) wc[w].reset();
            idle(vel, wc, target, pwm);
            finish();
            return;
        }
        if(level != acc_level){
            // Store the previous level's average
            if(acc_level >= 0 && acc_n > 0){
                r.level_pwm[acc_level] = acc_level * PID_SWEEP_STEP;
                for(int w = 0; w < 4; w++) r.level_vel[w][acc_level] = acc_vel[w] / acc_n;
                r.n_levels = acc_level + 1;
            }
            acc_level = level;
            acc_n = 0;
            for(int w = 0; w < 4; w++) acc_vel[w] = 0.0f;
        }
        int level_pwm = min(level * PID_SWEEP_STEP, 255);
        uint32_t t_in_level = t - level * PID_SWEEP_LEVEL_MS;
        if(t_in_level >= PID_SWEEP_LEVEL_MS - PID_SWEEP_AVG_MS){
            for(int w = 0; w < 4; w++) acc_vel[w] += vel[w];
            acc_n++;
        }
        for(int w = 0; w < 4; w++){
            target[w] = 0.0f;      // open loop: no target
            pwm[w] = level_pwm;
        }
        return;
    }
}
