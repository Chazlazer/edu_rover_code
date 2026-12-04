#include "odometry.h"
#include "hardware_configs.h"
#include "software_configs.h"

// Wheel positions from the rover's centre (x forward, y left), order LF, RF, LB, RB
static const float WX[4] = { 0.5f * WHEEL_BASE,   0.5f * WHEEL_BASE,  -0.5f * WHEEL_BASE,  -0.5f * WHEEL_BASE};
static const float WY[4] = { 0.5f * TRACK_WIDTH, -0.5f * TRACK_WIDTH,  0.5f * TRACK_WIDTH, -0.5f * TRACK_WIDTH};

#define DROPOUT_VEL 0.5f   // rad/s: "reads ~0"

static OdomState od;
static bool reset_pending = true;
static bool last_imu_heading = false;
static float yaw_offset = 0.0f;   // odom yaw = source yaw - yaw_offset
static float wheel_yaw = 0.0f;    // integrated wheel rotation (used without the IMU)

static float wrap_pi(float a){
    if(!isfinite(a)) return 0.0f;   // never loop forever / spread NaN on a bad input
    return remainderf(a, TWO_PI);
}

void odom_reset(){
    reset_pending = true;   // applied in odom_update on core 1 (it owns the state)
}

const OdomState &odom_state(){
    return od;
}

void odom_update(const float wheel_vel[4], const float steer_deg[4], const float wheel_pwm[4],
                 bool imu_ok, float imu_yaw, float imu_wz, float dt){
    // ---- Each wheel's ground velocity in the body frame ----
    float vix[4], viy[4];
    bool use[4];
    int n = 0;
    for(int i = 0; i < 4; i++){
        float d = steer_deg[i] * DEG_TO_RAD;
        float v = wheel_vel[i] * TIRE_RADIUS;
        vix[i] = v * cosf(d);
        viy[i] = v * sinf(d);
        // Motor pushing but encoder ~0: encoder dropped out, don't believe it
        use[i] = isfinite(vix[i]) && isfinite(viy[i]) &&
                 !(fabsf(wheel_pwm[i]) > ODOM_DROPOUT_PWM && fabsf(wheel_vel[i]) < DROPOUT_VEL);
        if(use[i]) n++;
    }

    // ---- Rotation rate ----
    // Rigid body: wheel velocity = (vx - wz*y, vy + wz*x). Wheels' best guess
    // for wz is the least-squares fit; the gyro is better when available.
    float num = 0.0f, den = 0.0f;
    for(int i = 0; i < 4; i++){
        if(!use[i]) continue;
        num += WX[i] * viy[i] - WY[i] * vix[i];
        den += WX[i] * WX[i] + WY[i] * WY[i];
    }
    float wz_wheels = (den > 0.0f) ? num / den : 0.0f;
    if(!isfinite(imu_yaw) || !isfinite(imu_wz)) imu_ok = false;
    if(!isfinite(dt) || dt < 0.0f || dt > 0.1f) dt = 0.0f;   // skip odd gaps
    float wz = imu_ok ? imu_wz : wz_wheels;

    // ---- Body velocity (centre of the rover) ----
    float vx = 0.0f, vy = 0.0f;
    if(n > 0){
        for(int i = 0; i < 4; i++){
            if(!use[i]) continue;
            vx += vix[i] + wz * WY[i];
            vy += viy[i] - wz * WX[i];
        }
        vx /= n;
        vy /= n;
    }

    // ---- Heading ----
    wheel_yaw = wrap_pi(wheel_yaw + wz_wheels * dt);
    float src_yaw = imu_ok ? imu_yaw : wheel_yaw;
    float prev_yaw = od.yaw;
    if(reset_pending){
        reset_pending = false;
        od.x = od.y = od.distance = 0.0f;
        yaw_offset = src_yaw;
        prev_yaw = 0.0f;
    }else if(imu_ok != last_imu_heading){
        // Switched heading source (IMU finished calibrating): carry on from
        // the current heading instead of jumping
        yaw_offset = wrap_pi(src_yaw - od.yaw);
    }
    last_imu_heading = imu_ok;
    od.yaw = wrap_pi(src_yaw - yaw_offset);

    // ---- Position: body velocity rotated into the odom frame, using the
    // heading halfway through this step ----
    float mid = prev_yaw + 0.5f * wrap_pi(od.yaw - prev_yaw);
    float c = cosf(mid), s = sinf(mid);
    od.x += (vx * c - vy * s) * dt;
    od.y += (vx * s + vy * c) * dt;
    od.distance += sqrtf(vx * vx + vy * vy) * dt;

    od.vx = vx;
    od.vy = vy;
    od.wz = wz;
    od.imu_heading = imu_ok;
    od.wheels_used = n;
}
