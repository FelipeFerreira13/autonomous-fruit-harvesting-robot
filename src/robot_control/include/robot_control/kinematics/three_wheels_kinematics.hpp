#ifndef THREE_WHEELED_KINEMATICS
#define THREE_WHEELED_KINEMATICS

#include <cmath>
#include <vector>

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

    int l_ = 0;
    int r_ = 1;
    int b_ = 2;

    double R; // wheel radius
    double L; // distance from robot center to wheel
    double max_motor_speed_;

private:

};



#endif // THREE_WHEELED_KINEMATICS

