#include "controller.h"
#include "hardware_configs.h"
#include "nrf.h"
#include "math.h"
#include "pid.h"
#include "lowpass_filter.h"
#include "Encoder.h"
#include "Servo.h"
#include "motors.h"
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
            // Check if we're already in Side mode
            if(side_flag == false){
                // Get current time
                unsigned long current_time = millis();
                // Check to see if servos are in correct position
                if(rover.steering_angle_left_front < rover.steering_angle_right_front){
                    rover.steering_angle_left_front  = -1.52;
                    // rover.steering_angle_right_front = 1.2;
                    // rover.steering_angle_left_back   = 1.2;
                    rover.steering_angle_right_back  = -1.52;
                }
                side_flag = true;
            }

            // If they're not move servos to position

            // Make sure 1 servo on both ends starts first

            // Wait 500ms until the other servo can start moving
            // to make sure non collide with eachother


            if(servo_position_flag == false){
            unsigned long start_time = millis();
                if(!side_flag){
                    unsigned long curr_time = millis();
                    if((curr_time - prev_time) >= 500){

                    }
                }
            }
            side_flag = true;
            break;
        case STANDBY:
            standby_flag = true;
            run_standby();
            break;
    }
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

void Controller::run_spin(){

    // Calculate Steering Angles
    rover.steering_angle_left_front  = -1.2;
    rover.steering_angle_right_front = 1.2;
    rover.steering_angle_left_back   = 1.2;
    rover.steering_angle_right_back  = -1.2;

    if(abs(m_target_radius)>0.01){
        m_theta_dot = max(min(m_target_vel,MAX_WHEEL_VELOCITY),-MAX_WHEEL_VELOCITY)/m_target_radius;

    }
    else{
        m_theta_dot = m_target_vel / TIRE_RADIUS;
        // Front Wheel Velocities
        rover.velocity_left_front  = -m_theta_dot;
        rover.velocity_right_front = m_theta_dot;

        // Back Wheel Velocities
        rover.velocity_left_back  = -m_theta_dot;
        rover.velocity_right_back = m_theta_dot; 
    }
}

void Controller::run_ackerman(){
    // Reset Controller
    // m_target_radius = 0.0;
    // m_target_vel = 0.0;

    // Calculate Wheel Angles
    // rover.steering_angle_left_front  = atan(WHEEL_BASE/(m_target_radius - 0.5*TRACK_WIDTH));
    // rover.steering_angle_right_front = atan(WHEEL_BASE/(m_target_radius + 0.5*TRACK_WIDTH));

    // Find Steering Anlge Delta
    float phi = m_steering_angle*_PI/180;

    // Find Target Radius
    m_target_radius = tan(phi)/WHEEL_BASE;
    // Serial.print(m_target_radius);
    // Serial.print(" ");
    
    // Calculate Steering Angles
    rover.steering_angle_left_front  = atan((2*WHEEL_BASE*sin(phi))/(2*WHEEL_BASE*cos(phi) - TRACK_WIDTH*sin(phi)));
    rover.steering_angle_right_front = atan((2*WHEEL_BASE*sin(phi))/(2*WHEEL_BASE*cos(phi) + TRACK_WIDTH*sin(phi)));
    rover.steering_angle_left_back   = 0.0;
    rover.steering_angle_right_back  = 0.0;

    // Find Target Theta Dot
    if(abs(m_target_radius)>0.01){
        m_theta_dot = max(min(m_target_vel,MAX_WHEEL_VELOCITY),-MAX_WHEEL_VELOCITY)/m_target_radius;
        float left_back_radius   = m_target_radius + 0.5*TRACK_WIDTH;
        float right_back_radius  = m_target_radius - 0.5*TRACK_WIDTH;
        float left_front_radius  = sqrt(pow(left_back_radius,2) + pow(WHEEL_BASE,2));
        float right_front_radius = sqrt(pow(right_back_radius,2) + pow(WHEEL_BASE,2));

        // Front Wheel Velocities
        rover.velocity_left_front  = m_theta_dot * left_front_radius /TIRE_RADIUS;
        rover.velocity_right_front = m_theta_dot * right_front_radius/TIRE_RADIUS;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot * left_back_radius /TIRE_RADIUS;
        rover.velocity_right_back = m_theta_dot * right_back_radius/TIRE_RADIUS; 
        m_theta_dot = m_target_vel / TIRE_RADIUS;

        rover.velocity_left_front  = m_theta_dot;
        rover.velocity_right_front = m_theta_dot;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot;
        rover.velocity_right_back = m_theta_dot; 

    }
    else{
        m_theta_dot = m_target_vel / TIRE_RADIUS;
        // Front Wheel Velocities
        rover.velocity_left_front  = m_theta_dot;
        rover.velocity_right_front = m_theta_dot;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot;
        rover.velocity_right_back = m_theta_dot; 
    }


}

void Controller::run_d_ackerman(){
    float phi = m_steering_angle*_PI/180;
    m_target_radius = tan(phi)/WHEEL_BASE;
    float L = WHEEL_BASE/2;
    // Calculate Steering Angles
    rover.steering_angle_left_front  = atan((2*L*sin(phi))/(2*L*cos(phi)  + TRACK_WIDTH*sin(phi)));
    rover.steering_angle_right_front = atan((2*L*sin(phi))/(2*L*cos(phi)  - TRACK_WIDTH*sin(phi)));
    rover.steering_angle_left_back   = -atan((2*L*sin(phi))/(2*L*cos(phi) + TRACK_WIDTH*sin(phi)));
    rover.steering_angle_right_back  = -atan((2*L*sin(phi))/(2*L*cos(phi) - TRACK_WIDTH*sin(phi)));

    // Find Target Theta Dot
    if(abs(m_target_radius)>0.01){
        m_theta_dot = max(min(m_target_vel,MAX_WHEEL_VELOCITY),-MAX_WHEEL_VELOCITY)/m_target_radius;
        float left_back_radius   = sqrt(pow(left_back_radius ,2) + pow(L,2));
        float right_back_radius  = sqrt(pow(right_back_radius,2) + pow(L,2));
        float left_front_radius  = sqrt(pow(left_back_radius ,2) + pow(L,2));
        float right_front_radius = sqrt(pow(right_back_radius,2) + pow(L,2));

        // Front Wheel Velocities
        rover.velocity_left_front  = m_theta_dot * left_front_radius /TIRE_RADIUS;
        rover.velocity_right_front = m_theta_dot * right_front_radius/TIRE_RADIUS;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot * left_back_radius /TIRE_RADIUS;
        rover.velocity_right_back = m_theta_dot * right_back_radius/TIRE_RADIUS; 
        m_theta_dot = m_target_vel / TIRE_RADIUS;

        rover.velocity_left_front  = m_theta_dot;
        rover.velocity_right_front = m_theta_dot;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot;
        rover.velocity_right_back = m_theta_dot; 

    }
    else{
        m_theta_dot = m_target_vel / TIRE_RADIUS;
        // Front Wheel Velocities
        rover.velocity_left_front  = m_theta_dot;
        rover.velocity_right_front = m_theta_dot;

        // Back Wheel Velocities
        rover.velocity_left_back  = m_theta_dot;
        rover.velocity_right_back = m_theta_dot; 
    }
}

void Controller::run_standby(){
    rover.steering_angle_left_front  = -1.2;
    rover.steering_angle_right_front = 1.2;
    rover.steering_angle_left_back   = 1.2;
    rover.steering_angle_right_back  = -1.2;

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

}