#include <Arduino.h>
#include <Wire.h>

#include "imu.h"
#include "hardware_configs.h"
#include "software_configs.h"

// ---- MPU9250 / MPU6500 registers ----
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_CONFIG2 0x1D
#define REG_INT_PIN_CFG   0x37
#define REG_INT_ENABLE    0x38
#define REG_ACCEL_XOUT_H  0x3B
#define REG_PWR_MGMT_1    0x6B
#define REG_PWR_MGMT_2    0x6C
#define REG_WHO_AM_I      0x75

#define GYRO_LSB_PER_DPS  65.5f     // +/-500 dps range
#define ACCEL_LSB_PER_G   8192.0f   // +/-4 g range
#define G_MS2             9.80665f

#define CAL_SAMPLES       200       // 1 s at 200 Hz
#define CAL_MAX_DEV       0.05f     // rad/s (~3 deg/s): more than this = rover moved, restart
#define POLL_FALLBACK_US  20000     // no interrupt for this long -> read anyway

static ImuState st;
static uint8_t who = 0;

// Chip axes -> rover axes (rows: rover x, y, z in chip coordinates)
static float M[3][3];

static float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
static float bias[3] = {0, 0, 0};
static uint32_t last_sample_us = 0;

// gyro calibration
static float cal_sum[3], cal_acc[3];
static int cal_n = 0;

// ---------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------
static bool write_reg(uint8_t reg, uint8_t val){
    Wire1.beginTransmission(IMU_I2C_ADDR);
    Wire1.write(reg);
    Wire1.write(val);
    return Wire1.endTransmission() == 0;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint8_t n){
    Wire1.beginTransmission(IMU_I2C_ADDR);
    Wire1.write(reg);
    if(Wire1.endTransmission(false) != 0) return false;
    if(Wire1.requestFrom((uint8_t)IMU_I2C_ADDR, n) != n) return false;
    for(uint8_t i = 0; i < n; i++) buf[i] = Wire1.read();
    return true;
}

// ---------------------------------------------------------------------------
// Axis mapping
// ---------------------------------------------------------------------------
static void axis_row(int code, float row[3]){
    row[0] = row[1] = row[2] = 0.0f;
    int a = abs(code);
    if(a >= 1 && a <= 3) row[a - 1] = (code > 0) ? 1.0f : -1.0f;
}

static void setup_axes(){
    axis_row(IMU_AXIS_FORWARD, M[0]);
    axis_row(IMU_AXIS_LEFT, M[1]);
    // up = forward x left
    M[2][0] = M[0][1] * M[1][2] - M[0][2] * M[1][1];
    M[2][1] = M[0][2] * M[1][0] - M[0][0] * M[1][2];
    M[2][2] = M[0][0] * M[1][1] - M[0][1] * M[1][0];
}

static void to_body(const float c[3], float b[3]){
    for(int i = 0; i < 3; i++) b[i] = M[i][0] * c[0] + M[i][1] * c[1] + M[i][2] * c[2];
}

// ---------------------------------------------------------------------------
// Attitude
// ---------------------------------------------------------------------------
static void set_from_accel(float ax, float ay, float az){
    // Level attitude from gravity, yaw 0
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    float cr = cosf(roll * 0.5f),  sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    q0 = cr * cp;
    q1 = sr * cp;
    q2 = cr * sp;
    q3 = -sr * sp;
}

// Mahony filter, gyro (rad/s) + accelerometer (any unit), body frame
static void mahony(float gx, float gy, float gz, float ax, float ay, float az, float dt){
    float norm = sqrtf(ax * ax + ay * ay + az * az);
    // Only trust the accelerometer as "up" when it reads about 1 g
    // (not while bumping or accelerating hard)
    if(norm > 0.85f * G_MS2 && norm < 1.15f * G_MS2){
        ax /= norm; ay /= norm; az /= norm;
        // Up direction according to the current estimate
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
        // Error = measured up x estimated up
        float ex = ay * vz - az * vy;
        float ey = az * vx - ax * vz;
        float ez = ax * vy - ay * vx;
        gx += IMU_MAHONY_KP * ex;
        gy += IMU_MAHONY_KP * ey;
        gz += IMU_MAHONY_KP * ez;
    }
    gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
    float a = q0, b = q1, c = q2;
    q0 += -b * gx - c * gy - q3 * gz;
    q1 +=  a * gx + c * gz - q3 * gy;
    q2 +=  a * gy - b * gz + q3 * gx;
    q3 +=  a * gz + b * gy - c * gx;
    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 /= norm; q1 /= norm; q2 /= norm; q3 /= norm;
}

static void update_euler(){
    st.qw = q0; st.qx = q1; st.qy = q2; st.qz = q3;
    st.roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    float s = 2.0f * (q0 * q2 - q3 * q1);
    st.pitch = asinf(constrain(s, -1.0f, 1.0f));
    st.yaw   = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

// ---------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------
bool imu_init(){
    memset(&st, 0, sizeof(st));
    st.qw = 1.0f;
    setup_axes();
    if(IMU_INT_PIN >= 0) pinMode(IMU_INT_PIN, INPUT);

    uint8_t id = 0;
    if(!read_regs(REG_WHO_AM_I, &id, 1)) return false;
    who = id;
    if(id != 0x71 && id != 0x73 && id != 0x70) return false;

    write_reg(REG_PWR_MGMT_1, 0x80);    // reset
    delay(100);
    write_reg(REG_PWR_MGMT_1, 0x01);    // best clock source
    delay(10);
    write_reg(REG_PWR_MGMT_2, 0x00);    // accel + gyro on
    write_reg(REG_CONFIG, 0x03);        // gyro low-pass 41 Hz, 1 kHz internal rate
    write_reg(REG_SMPLRT_DIV, 4);       // 1 kHz / 5 = 200 Hz output
    write_reg(REG_GYRO_CONFIG, 0x08);   // +/-500 dps
    write_reg(REG_ACCEL_CONFIG, 0x08);  // +/-4 g
    write_reg(REG_ACCEL_CONFIG2, 0x03); // accel low-pass 41 Hz
    write_reg(REG_INT_PIN_CFG, 0x30);   // INT active high, push-pull, latched, cleared by any read
    write_reg(REG_INT_ENABLE, 0x01);    // data-ready interrupt

    st.ok = true;
    last_sample_us = micros();
    return true;
}

uint8_t imu_who_am_i(){
    return who;
}

const ImuState &imu_state(){
    return st;
}

bool imu_update(bool stationary){
    if(!st.ok) return false;

    uint32_t now = micros();
    bool ready = false;
    if(IMU_INT_PIN >= 0 && digitalRead(IMU_INT_PIN)){
        ready = true;
        st.int_seen = true;
    }else if(now - last_sample_us > (st.int_seen ? POLL_FALLBACK_US : 5000u)){
        ready = true;   // no interrupt wired / seen: poll at ~200 Hz
    }
    if(!ready) return false;

    uint8_t raw[14];
    if(!read_regs(REG_ACCEL_XOUT_H, raw, 14)) return false;

    float dt = (now - last_sample_us) * 1e-6f;
    last_sample_us = now;
    dt = constrain(dt, 0.001f, 0.02f);

    float ca[3], cg[3];
    for(int i = 0; i < 3; i++){
        int16_t a = (int16_t)((raw[2 * i] << 8) | raw[2 * i + 1]);
        int16_t g = (int16_t)((raw[8 + 2 * i] << 8) | raw[8 + 2 * i + 1]);
        ca[i] = a / ACCEL_LSB_PER_G * G_MS2;
        cg[i] = g / GYRO_LSB_PER_DPS * DEG_TO_RAD;
    }
    float acc[3], gyr[3];
    to_body(ca, acc);
    to_body(cg, gyr);
    st.ax = acc[0]; st.ay = acc[1]; st.az = acc[2];
    st.samples++;

    // ---- Gyro bias calibration: 1 s of stillness after power-up ----
    if(!st.calibrated){
        if(cal_n >= 20){
            for(int i = 0; i < 3; i++){
                if(fabsf(gyr[i] - cal_sum[i] / cal_n) > CAL_MAX_DEV){ cal_n = 0; break; }   // moved: start over
            }
        }
        if(cal_n == 0){
            for(int i = 0; i < 3; i++){ cal_sum[i] = 0; cal_acc[i] = 0; }
        }
        for(int i = 0; i < 3; i++){ cal_sum[i] += gyr[i]; cal_acc[i] += acc[i]; }
        cal_n++;
        set_from_accel(acc[0], acc[1], acc[2]);   // meanwhile: attitude from gravity only
        if(cal_n >= CAL_SAMPLES){
            for(int i = 0; i < 3; i++) bias[i] = cal_sum[i] / cal_n;
            set_from_accel(cal_acc[0] / cal_n, cal_acc[1] / cal_n, cal_acc[2] / cal_n);
            st.calibrated = true;
        }
        st.wx = st.wy = st.wz = 0.0f;
        update_euler();
        return true;
    }

    float w[3] = {gyr[0] - bias[0], gyr[1] - bias[1], gyr[2] - bias[2]};

    // ---- Keep the bias up to date while the rover is standing still ----
    if(stationary && fabsf(w[0]) < CAL_MAX_DEV && fabsf(w[1]) < CAL_MAX_DEV && fabsf(w[2]) < CAL_MAX_DEV){
        for(int i = 0; i < 3; i++){
            bias[i] += IMU_BIAS_TRACK * (gyr[i] - bias[i]);
            w[i] = gyr[i] - bias[i];
        }
    }

    st.wx = w[0]; st.wy = w[1]; st.wz = w[2];
    mahony(w[0], w[1], w[2], acc[0], acc[1], acc[2], dt);
    update_euler();
    return true;
}
