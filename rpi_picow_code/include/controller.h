#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <Arduino.h>  // must come before hardware_configs.h (its MOSI/MISO/SCK macros clash otherwise)
#include "hardware_configs.h"
#include "software_configs.h"
#include "nrf.h"
#include "imu.h"

#define SPIN 0
#define ACKERMAN 1
#define DOUBLE_ACKERMAN 2
#define SIDE 3
#define STANDBY 4
#define PENDULUM 5

// enum class State{
//     SPIN,
//     ACKERMAN,
//     DOUBLE_ACKERMAN,
//     SIDE,
//     STANDBY,
//     PENDULUM,
// };

struct Rover_t
{
    float steering_angle_left_front;
    float steering_angle_right_front;
    float steering_angle_left_back;
    float steering_angle_right_back;
    float velocity_left_front;
    float velocity_right_front;
    float velocity_left_back;
    float velocity_right_back;

    // Battery
    float bat_percent;

    // XY position Data
    float x_position;
    float y_position;

    // Attitude
    float qw;
    float qx;
    float qy;
    float qz;

    float heading;
};

class Controller{
    public:
        Controller();
        void setState(int newState);
        int getCurrentState();
        void run_ackerman();
        void run_d_ackerman();
        void run_standby();
        void run_side();
        void run_spin();
        void set_target_vel(float _target_vel);
        void set_target_radius(float _target_radius);
        void set_target_steering_angle(float _angle);
        void set_all_wheel_speeds(float w);
        Rover_t rover;

    private:
        int currentState;
        bool spin_flag;
        bool ackerman_flag;
        bool double_ackerman_flag;
        bool pendulum_flag;
        bool side_flag;
        bool standby_flag;
        bool servo_position_flag;
        void resetFlags();
        void set_wheel_speeds_from_radii(float w, float r_lf, float r_rf, float r_lb, float r_rb);
        void apply_wheel_limits();
        float m_target_vel = 0;
        float m_target_radius = 0;
        float m_steering_angle = 0.0;
        float m_theta_dot = 0.0;
        unsigned long spin_time = 0;
        bool enabled;
};

#endif