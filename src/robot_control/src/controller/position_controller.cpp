#include "robot_control/controller/position_controller.hpp"

geometry_msgs::msg::Twist PositionController::PositionDriver( Pose2D current, Pose2D target ) {

    // if     ( current.theta < 0   ){ current.theta += 360; }
    // else if( current.theta > 360 ){ current.theta -= 360; }
            
    double desired_position[3] = {  target.x,  target.y,  target.theta };   // [cm], [cm], [degrees]
    double current_position[3] = { current.x, current.y, current.theta };   // [cm], [cm], [degrees]

    double x_diff  = desired_position[0] - current_position[0];
    double y_diff  = desired_position[1] - current_position[1];
    double th_diff = desired_position[2] - current_position[2];

    double move_ang       = std::atan2( y_diff, x_diff ); // [rad]
    double move_magnitude = std::sqrt( std::pow( x_diff, 2 ) + std::pow( y_diff, 2 ) ); // [cm]

    //When the robot reaches the linear goal tries to reach the desired angle
    if ( std::abs(move_magnitude) < linear_tolerance || reach_linear_tol ){
        reach_linear_tol = true;
        move_magnitude = 0;
        if ( desired_position[2] == -1 ){ th_diff = 0; }
    }
    else{
        move_ang = (move_ang / M_PI) * 180;         // [degrees]    
        th_diff = move_ang - current_position[2];
    }

    if      ( th_diff < -180 ) { th_diff = th_diff + 360; }
    else if ( th_diff >  180 ) { th_diff = th_diff - 360; }

    linear_x = ((move_magnitude / linear_slowdown_dist ) * max_linear_speed);
    linear_x =  std::max( std::min( linear_x, max_linear_speed ), -1 * max_linear_speed );

    // linear_y = ((move_magnitude / linear_slowdown_dist ) * max_linear_speed);
    // linear_y =  std::max(  std::min( linear_y, max_linear_speed ), -1 * max_linear_speed );

    double angular = (th_diff / angular_slowdown_dist) * max_ang_speed; 
    angular =  std::max(  std::min( angular, max_ang_speed ), -1 * max_ang_speed );
    if( std::abs(th_diff) > angular_tolerance && std::abs(angular) < min_ang_speed ){
        angular < 0 ? angular = -min_ang_speed : angular = min_ang_speed;
    }

    if ( std::abs(th_diff) > 10 ){ linear_x = 0; linear_y = 0; }

    if ( std::abs(move_magnitude) < linear_tolerance && std::abs(th_diff) < angular_tolerance ) 
        { linear_x = 0; linear_y = 0; angular = 0; reach_linear_tol = false; }

    // Utils::rotate( linear_x, linear_y, -current.theta * ( M_PI / 180.0 ) );

    geometry_msgs::msg::Twist cmd;

    cmd.linear.x = linear_x;
    cmd.linear.y = linear_y;
    cmd.linear.z = 0.0;
    
    cmd.angular.x = 0.0;
    cmd.angular.y = 0.0;
    cmd.angular.z = angular;
    
    return cmd;    
}

bool PositionController::isZeroCmd(const geometry_msgs::msg::Twist & cmd)
{
  return
    cmd.linear.x  == 0.0 &&
    cmd.linear.y  == 0.0 &&
    cmd.linear.z  == 0.0 &&
    cmd.angular.x == 0.0 &&
    cmd.angular.y == 0.0 &&
    cmd.angular.z == 0.0;
}

