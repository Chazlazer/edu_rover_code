#include "steering.h"
#include "controller.h"
#include "hardware_configs.h"
#include "software_configs.h"

// Per-wheel servo setup
struct WheelServoConfig
{
    int pin;
    float min_deg;      // allowed wheel angle range (controller convention)
    float max_deg;
    uint8_t group;      // stagger group: 0 moves first
    float pose_sign;    // which way this wheel turns for side/spin/park (+1 = left)
};

static const WheelServoConfig CFG[WHEEL_COUNT] = {
    /* LF */ {SERVO_4, WHEEL_LF_MIN_DEG, WHEEL_LF_MAX_DEG, WHEEL_LF_GROUP, -1.0f},
    /* RF */ {SERVO_3, WHEEL_RF_MIN_DEG, WHEEL_RF_MAX_DEG, WHEEL_RF_GROUP, +1.0f},
    /* LB */ {SERVO_2, WHEEL_LB_MIN_DEG, WHEEL_LB_MAX_DEG, WHEEL_LB_GROUP, +1.0f},
    /* RB */ {SERVO_1, WHEEL_RB_MIN_DEG, WHEEL_RB_MAX_DEG, WHEEL_RB_GROUP, -1.0f},
};

#define CAL_ENTRY(W) {WHEEL_##W##_MIN_US, WHEEL_##W##_MAX_US,                        \
                      {WHEEL_##W##_TRIM_US, WHEEL_##W##_SIDE_US,                       \
                       WHEEL_##W##_SPIN_US, WHEEL_##W##_PARK_US},                      \
                      WHEEL_##W##_US_PER_DEG}

const ServoCal SERVO_CAL_DEFAULT[WHEEL_COUNT] = {CAL_ENTRY(LF), CAL_ENTRY(RF), CAL_ENTRY(LB), CAL_ENTRY(RB)};

// Active calibration (control core). Starts at the configured values.
static ServoCal cal_active[WHEEL_COUNT] = {CAL_ENTRY(LF), CAL_ENTRY(RF), CAL_ENTRY(LB), CAL_ENTRY(RB)};

static const char *WHEEL_NAMES[WHEEL_COUNT] = {"LF", "RF", "LB", "RB"};
static const char *POSE_NAMES[POSE_COUNT] = {"TRIM", "SIDE", "SPIN", "PARK"};

const char *wheel_name(int w){
    return (w >= 0 && w < WHEEL_COUNT) ? WHEEL_NAMES[w] : "?";
}

int wheel_from_name(const char *name){
    for(int w = 0; w < WHEEL_COUNT; w++){
        if(strcasecmp(name, WHEEL_NAMES[w]) == 0) return w;
    }
    return -1;
}

const char *pose_name(int pose){
    return (pose >= 0 && pose < POSE_COUNT) ? POSE_NAMES[pose] : "?";
}

int pose_for_mode(int mode){
    switch(mode){
        case SIDE:    return POSE_SIDE;
        case SPIN:    return POSE_SPIN;
        case STANDBY: return POSE_PARK;
        default:      return POSE_STRAIGHT;   // Ackerman, double Ackerman, pendulum
    }
}

float pose_angle_deg(int w, int pose){
    switch(pose){
        case POSE_SIDE: return CFG[w].pose_sign * 90.0f;
        case POSE_SPIN: return CFG[w].pose_sign * atanf(WHEEL_BASE / TRACK_WIDTH) * 180.0f / PI;
        case POSE_PARK: return CFG[w].pose_sign * STANDBY_ANGLE_DEG;
        default:        return 0.0f;
    }
}

int servo_cal_deg_to_us(int w, const ServoCal &c, int pose, float deg){
    float us = c.pose_us[pose] + (deg - pose_angle_deg(w, pose)) * c.us_per_deg;
    return constrain((int)lroundf(us), c.min_us, c.max_us);
}

float servo_cal_us_to_deg(int w, const ServoCal &c, int pose, int us){
    return pose_angle_deg(w, pose) + (us - c.pose_us[pose]) / c.us_per_deg;
}

void steering_set_cal(int w, const ServoCal &c){
    if(c.min_us >= c.max_us || fabsf(c.us_per_deg) < 0.5f) return;
    cal_active[w] = c;
}

float steering_min_deg(int w){
    return CFG[w].min_deg;
}

float steering_max_deg(int w){
    return CFG[w].max_deg;
}

static float clamp_to_limits(int w, float deg){
    return constrain(deg, steering_min_deg(w), steering_max_deg(w));
}

// How far an angle is outside a wheel's range (0 if inside)
static float distance_outside(int w, float deg){
    float lo = steering_min_deg(w), hi = steering_max_deg(w);
    if(deg < lo) return lo - deg;
    if(deg > hi) return deg - hi;
    return 0.0f;
}

void steering_fit_to_limits(int w, float &angle_deg, float &speed){
    // Candidates: the angle itself, or the same rolling line flipped 180 deg
    const float candidates[3] = {angle_deg, angle_deg - 180.0f, angle_deg + 180.0f};
    int best = 0;
    for(int i = 1; i < 3; i++){
        if(distance_outside(w, candidates[i]) < distance_outside(w, candidates[best])) best = i;
    }
    angle_deg = clamp_to_limits(w, candidates[best]);
    if(best != 0) speed = -speed;
}

void SteeringServos::begin(){
    for(int w = 0; w < WHEEL_COUNT; w++){
        // Hardware limit is the wide test range; normal steering is held to
        // each wheel's MIN_US..MAX_US in write()
        m_servo[w].attach(CFG[w].pin, SERVO_TEST_MIN_US, SERVO_TEST_MAX_US);
    }
}

void SteeringServos::write_us(int w, int us){
    m_servo[w].writeMicroseconds(us);
    m_out_us[w] = us;
}

void SteeringServos::write(int w, float deg){
    write_us(w, servo_cal_deg_to_us(w, cal_active[w], m_pose, deg));
}

void SteeringServos::set_holds(const int us[WHEEL_COUNT]){
    for(int w = 0; w < WHEEL_COUNT; w++){
        m_hold_us[w] = us[w] > 0 ? constrain(us[w], SERVO_TEST_MIN_US, SERVO_TEST_MAX_US) : 0;
    }
}

void SteeringServos::update(const float target_deg[WHEEL_COUNT]){
    uint32_t now = millis();

    // Start a staggered move if the pose changed or any wheel has a big jump
    // to make. The very first update counts too, since we don't know where
    // the servos are at power-up.
    if(!m_staggering){
        bool big = (m_pose != m_last_pose);
        for(int w = 0; w < WHEEL_COUNT && !big; w++){
            float target = clamp_to_limits(w, target_deg[w]);
            if(!m_has_output[w] || fabsf(target - m_out[w]) > SERVO_BIG_MOVE_DEG) big = true;
        }
        if(big){
            m_staggering = true;
            m_stagger_start_ms = now;
        }
    }
    m_last_pose = m_pose;

    uint8_t last_group = 0;
    for(int w = 0; w < WHEEL_COUNT; w++){
        last_group = max(last_group, CFG[w].group);

        // During a stagger each wheel waits for its group's turn; until then
        // it holds its previous pulse (or stays unpowered if it has none yet)
        bool released = !m_staggering ||
                        (now - m_stagger_start_ms) >= (uint32_t)CFG[w].group * SERVO_STAGGER_MS;

        if(m_hold_us[w] > 0){
            // Calibration menu: this wheel holds a commanded pulse
            write_us(w, m_hold_us[w]);
            m_out[w] = servo_cal_us_to_deg(w, cal_active[w], m_pose, m_hold_us[w]);
            m_has_output[w] = true;
        }else if(released){
            m_out[w] = clamp_to_limits(w, target_deg[w]);
            m_has_output[w] = true;
            write(w, m_out[w]);
        }
        // not released yet: keep sending the old pulse (PWM keeps running)
    }

    // Once the last group has started, finish the stagger and allow time to settle
    if(m_staggering && (now - m_stagger_start_ms) >= (uint32_t)last_group * SERVO_STAGGER_MS){
        m_staggering = false;
        m_settle_until_ms = now + SERVO_SETTLE_MS;
    }
}

bool SteeringServos::moving() const{
    return m_staggering || (int32_t)(m_settle_until_ms - millis()) > 0;
}
