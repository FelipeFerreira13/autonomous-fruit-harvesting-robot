#ifndef THREE_WHEELED_KINEMATICS
#define THREE_WHEELED_KINEMATICS

#include <cmath>

#include "utils/UtilsGeneral.h"

#include "geometry_msgs/msg/twist.hpp"

struct ThreeWheelsSpeeds {
    double left;  
    double right; 
    double back;  
};

class ThreeWheeledKimematics {
public:
    ThreeWheeledKimematics(){}
    ThreeWheeledKimematics(double wheel_radius, double robot_radius, double max_motor_speed);

    Twist2D forward(double left_vel, double right_vel, double back_vel);
    ThreeWheelsSpeeds inverse(Twist2D twist);

    double WheelSpeed( int encoder, double time );

    int l_ = 2;
    int r_ = 1;
    int b_ = 3;

    double max_motor_speed_ = 0.5;

    double R = 0.0; // wheel radius
    double L = 0.2; // distance from robot center to wheel
    double ticks_per_rotation_ = 1464;
    
private:

};



#endif // THREE_WHEELED_KINEMATICS

