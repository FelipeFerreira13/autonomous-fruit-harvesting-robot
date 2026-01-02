#include "robot_control/kinematics/three_wheels_kinematics.hpp"

ThreeWheeledKimematics::ThreeWheeledKimematics(double wheel_radius, double robot_radius, double max_motor_speed) 
    : R(wheel_radius), L(robot_radius), max_motor_speed_(max_motor_speed) {}

Twist2D ThreeWheeledKimematics::forward(double left_vel, double right_vel, double back_vel){

    Twist2D twist;

    twist.vx    =  (left_vel - right_vel) / std::sqrt(3.0);
    twist.vy    =  (-right_vel + 2.0*back_vel - left_vel) / 3.0; 
    twist.omega = -(back_vel + right_vel + left_vel) / (3.0 * L);

    return twist;
}

ThreeWheelsSpeeds ThreeWheeledKimematics::inverse(Twist2D twist){

    ThreeWheelsSpeeds wheels;
    
    wheels.left  = ( ( std::sqrt(3.0) * twist.vx - twist.vy) / 2.0 - ( L * twist.omega) );  // [m/s]
    wheels.right = ( (-std::sqrt(3.0) * twist.vx - twist.vy) / 2.0 - ( L * twist.omega) );  // [m/s]
    wheels.back  = ( twist.vy - ( L * twist.omega) );  // [m/s]

    wheels.left  /= max_motor_speed_;
    wheels.right /= max_motor_speed_;
    wheels.back  /= max_motor_speed_;

    return wheels;
}

double ThreeWheeledKimematics::WheelSpeed( int encoder, double time ){
    double speed  = ((2 * M_PI * R * encoder) / (ticks_per_rotation_ * time));   // [cm/s]

    if ( time == 0 ) { speed  = 0; }

    return speed;
}