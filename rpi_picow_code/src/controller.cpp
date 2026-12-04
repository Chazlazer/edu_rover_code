#include "controller.h"
#include "hardware_configs.h"
#include "nrf.h"
#include "math.h"
#include "pid.h"
#include "lowpass_filter.h"
#include "Encoder.h"
#include "motors.h"
#include "steering.h"
#include "software_configs.h"

// bool Encoder::init_pio_block = false;
// Encoder encoder1 = Encoder(pio0, 0, ENCA_1, 533.655);
// Encoder encoder2 = Encoder(pio0, 1, ENCA_2, 533.655);
// Encoder encoder3 = Encoder(pio0, 2, ENCA_3, 533.655);
// Encoder encoder4 = Encoder(pio0, 3, ENCA_4, 533.655);

unsigned long prev_time = 0;
// Constructor
Controller::Controller(): currentState(STANDBY){    
    // Serial.println("We Made it here: Controller Constructor");
    rover.steering_angle_left_front  = 0.0;
    rover.steering_angle_left_back   = 0.0;
    rover.steering_angle_right_back  = 0.0;
    rover.steering_angle_right_front = 0.0;
    rover.velocity_left_back   = 0.0;
    rover.velocity_left_front  = 0.0;
    rover.velocity_right_back  = 0.0;
    rover.velocity_right_front = 0.0;
}

void Controller::setState(int newState){
    // Serial.println("We made it here: Controller");

    // reset flags
    resetFlags();

    // Update State
    currentState = newState;
    
    switch(currentState){
        case SPIN:
            spin_flag = true;
            run_spin();
            break;
        case ACKERMAN:
            ackerman_flag = true;
            run_ackerman();
            break;
        case DOUBLE_ACKERMAN:
            run_d_ackerman();
            double_ackerman_flag = true;
            break;
        case PENDULUM:
            pendulum_flag = true;
            break;
        case SIDE:
            // Servo staggering for the 90 deg swing is handled by SteeringServos
            side_flag = true;
            run_side();
            break;
        case STANDBY:
            standby_flag = true;
            run_standby();
            break;
    }

    // Keep every wheel inside its allowed angle range (may flip a wheel
    // 180 deg and reverse its speed, which rolls along the same line)
    apply_wheel_limits();
}

int Controller::getCurrentState(){
    return currentState;
}

void Controller::resetFlags(){
    spin_flag = false;
    ackerman_flag = false;
    double_ackerman_flag = false;
    pendulum_flag = false;
    side_flag = false;
    standby_flag = false;
}

// ---------------------------------------------------------------------------
// Steering geometry
//
// Rover frame: x forward, y left. Positive steering angle = turn left (CCW),
// so the centre of the turn (ICR) is at y = +R on the left for a left turn and
// the LEFT wheels are the inner wheels. All angles below follow that rule.
//
// Wheel speeds: every wheel's speed is proportional to its distance from the
// ICR, so no tyre has to scrub. The speed command sets the speed of the
// FASTEST (outermost) wheel; the others are scaled down from it. Driving
// straight, all four get the full commanded speed, same as before.
// ---------------------------------------------------------------------------

static const float STRAIGHT_EPS = 1e-3f; // rad; below this steering counts as straight

// Fastest wheel speed (rad/s) for the current speed command
static float base_wheel_speed(float target_vel){
    return target_vel / TIRE_RADIUS;
}

void Controller::set_all_wheel_speeds(float w){
    rover.velocity_left_front  = w;
    rover.velocity_right_front = w;
    rover.velocity_left_back   = w;
    rover.velocity_right_back  = w;
}

// Scale four ICR distances so the largest one gets the full wheel speed
void Controller::set_wheel_speeds_from_radii(float w, float r_lf, float r_rf, float r_lb, float r_rb){
    float r_max = max(max(r_lf, r_rf), max(r_lb, r_rb));
    rover.velocity_left_front  = w * r_lf / r_max;
    rover.velocity_right_front = w * r_rf / r_max;
    rover.velocity_left_back   = w * r_lb / r_max;
    rover.velocity_right_back  = w * r_rb / r_max;
}

void Controller::run_spin(){
    // Turn on the spot about the rover's centre: each wheel points along the
    // circle through it, i.e. at atan(L/T) from straight
    const float a = atanf(WHEEL_BASE / TRACK_WIDTH);
    rover.steering_angle_left_front  = -a;
    rover.steering_angle_right_front =  a;
    rover.steering_angle_left_back   =  a;
    rover.steering_angle_right_back  = -a;

    // All wheels are the same distance from the centre, so same speed;
    // left side backwards, right side forwards (positive command = spin left)
    float w = base_wheel_speed(m_target_vel);
    rover.velocity_left_front  = -w;
    rover.velocity_left_back   = -w;
    rover.velocity_right_front =  w;
    rover.velocity_right_back  =  w;
}

void Controller::run_ackerman(){
    // Front-wheel steering, rear wheels straight. ICR is level with the rear axle.
    float phi = m_steering_angle * _PI / 180.0f;
    float w = base_wheel_speed(m_target_vel);

    rover.steering_angle_left_back  = 0.0f;
    rover.steering_angle_right_back = 0.0f;

    if(fabsf(phi) < STRAIGHT_EPS){
        rover.steering_angle_left_front  = 0.0f;
        rover.steering_angle_right_front = 0.0f;
        set_all_wheel_speeds(w);
        return;
    }

    // Turn radius at the middle of the rear axle (signed: + = turning left)
    const float L = WHEEL_BASE;
    const float half_t = 0.5f * TRACK_WIDTH;
    float R = L / tanf(phi);

    // Each front wheel points at the ICR (inner wheel turns more)
    rover.steering_angle_left_front  = atanf(L / (R - half_t));
    rover.steering_angle_right_front = atanf(L / (R + half_t));

    // Distance from each wheel to the ICR
    float r_lb = fabsf(R - half_t);
    float r_rb = fabsf(R + half_t);
    float r_lf = sqrtf(L * L + r_lb * r_lb);
    float r_rf = sqrtf(L * L + r_rb * r_rb);
    set_wheel_speeds_from_radii(w, r_lf, r_rf, r_lb, r_rb);
}

void Controller::run_d_ackerman(){
    // Four-wheel steering: rear wheels mirror the front, so the ICR is level
    // with the middle of the rover and the turn is twice as tight.
    float phi = m_steering_angle * _PI / 180.0f;
    float w = base_wheel_speed(m_target_vel);

    if(fabsf(phi) < STRAIGHT_EPS){
        rover.steering_angle_left_front  = 0.0f;
        rover.steering_angle_right_front = 0.0f;
        rover.steering_angle_left_back   = 0.0f;
        rover.steering_angle_right_back  = 0.0f;
        set_all_wheel_speeds(w);
        return;
    }

    // Half wheelbase: distance from the rover's centre to each axle
    const float half_l = 0.5f * WHEEL_BASE;
    const float half_t = 0.5f * TRACK_WIDTH;
    float R = half_l / tanf(phi);   // signed turn radius at the rover's centre

    float left  = atanf(half_l / (R - half_t));   // inner side for a left turn
    float right = atanf(half_l / (R + half_t));
    rover.steering_angle_left_front  =  left;
    rover.steering_angle_right_front =  right;
    rover.steering_angle_left_back   = -left;
    rover.steering_angle_right_back  = -right;

    // Front and back wheels on the same side are the same distance from the ICR
    float r_left  = sqrtf(half_l * half_l + (R - half_t) * (R - half_t));
    float r_right = sqrtf(half_l * half_l + (R + half_t) * (R + half_t));
    set_wheel_speeds_from_radii(w, r_left, r_right, r_left, r_right);
}

void Controller::run_standby(){
    const float a = STANDBY_ANGLE_DEG * _PI / 180.0f;
    rover.steering_angle_left_front  = -a;
    rover.steering_angle_right_front =  a;
    rover.steering_angle_left_back   =  a;
    rover.steering_angle_right_back  = -a;

    rover.velocity_left_front = 0.0;
    rover.velocity_right_front = 0.0;
    rover.velocity_left_back = 0.0;
    rover.velocity_right_back = 0.0;
}

void Controller::set_target_vel(float _target_vel){
    m_target_vel = _target_vel;
}

void Controller::set_target_radius(float _target_radius){
    m_target_radius = _target_radius;
}

void Controller::set_target_steering_angle(float _angle){
    m_steering_angle = _angle;
}

void Controller::run_side(){
    // Crab sideways: double Ackerman, but with every wheel turned 90 deg so the
    // rover's "forward" becomes its LEFT side.
    //
    // In that rotated frame the left wheels (LF, LB) are the new front axle and
    // the right wheels (RF, RB) the new back axle; the new wheelbase is the
    // track width and the new track width is the wheelbase:
    //   new front-left  = LB    new front-right = LF
    //   new back-left   = RB    new back-right  = RF
    // Positive speed = move left; negative (LT) = move right.
    // Steering: positive angle still means turning CCW.
    float phi = m_steering_angle * _PI / 180.0f;
    float w = m_target_vel / TIRE_RADIUS;
    const float quarter = _PI / 2.0f;

    float front_left = 0.0f, front_right = 0.0f;   // steering in the rotated frame
    float r_left = 1.0f, r_right = 1.0f;           // ICR distances (left'/right' side)

    if(fabsf(phi) >= 1e-3f){
        const float half_l = 0.5f * TRACK_WIDTH;    // rotated half wheelbase
        const float half_t = 0.5f * WHEEL_BASE;     // rotated half track
        float R = half_l / tanf(phi);
        front_left  = atanf(half_l / (R - half_t));
        front_right = atanf(half_l / (R + half_t));
        r_left  = sqrtf(half_l * half_l + (R - half_t) * (R - half_t));
        r_right = sqrtf(half_l * half_l + (R + half_t) * (R + half_t));
    }

    // Rotate back: actual angle = 90 deg + rotated-frame angle
    rover.steering_angle_left_back   = quarter + front_left;    // front-left'
    rover.steering_angle_left_front  = quarter + front_right;   // front-right'
    rover.steering_angle_right_back  = quarter - front_left;    // back-left'
    rover.steering_angle_right_front = quarter - front_right;   // back-right'

    // left' wheels = LB, RB; right' wheels = LF, RF
    set_wheel_speeds_from_radii(w, r_right, r_right, r_left, r_left);
    // apply_wheel_limits() (in setState) then flips LF and RB to -90 deg,
    // which their servos can reach, and reverses their speed to match.
}

void Controller::apply_wheel_limits(){
    float *angle[WHEEL_COUNT] = {&rover.steering_angle_left_front, &rover.steering_angle_right_front,
                                 &rover.steering_angle_left_back,  &rover.steering_angle_right_back};
    float *speed[WHEEL_COUNT] = {&rover.velocity_left_front, &rover.velocity_right_front,
                                 &rover.velocity_left_back,  &rover.velocity_right_back};
    for(int w = 0; w < WHEEL_COUNT; w++){
        float deg = *angle[w] * 180.0f / _PI;
        steering_fit_to_limits(w, deg, *speed[w]);
        *angle[w] = deg * _PI / 180.0f;
    }
}
