#ifndef POSITION
#define POSITION

#include <cmath>

#include "utils/UtilsGeneral.h"
#include "geometry_msgs/msg/twist.hpp"

class PositionController {
    public:
        PositionController(){}

        geometry_msgs::msg::Twist PositionDriver( Pose2D current, Pose2D target );
        bool isZeroCmd(const geometry_msgs::msg::Twist & cmd);

        double linear_x;
        double linear_y;

    private:
        double linear_tolerance  = 0.03;   // [m]
        double angular_tolerance = 2.0;    // [degrees]

        double linear_slowdown_dist = 0.1; // m
        double max_linear_speed = 0.2;     // m/s
        
        double angular_slowdown_dist = 25; // degrees
        double max_ang_speed = 1.0;        // rad/s

        bool reach_linear_tol  = false;

};

#endif // POSITION