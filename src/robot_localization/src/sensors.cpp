#include "robot_localization/sensors.hpp"

Sensor::Sensor() : Node("sensor_node") {

    right_sharp_sub_ = this->create_subscription<sensor_msgs::msg::Range>("robot/sensor/sharp/right/raw", 10, 
        std::bind(&Sensor::right_sharpCallback, this, std::placeholders::_1));
    left_sharp_sub_ = this->create_subscription<sensor_msgs::msg::Range>("robot/sensor/sharp/left/raw", 10, 
        std::bind(&Sensor::left_sharpCallback, this, std::placeholders::_1));
    arm_sharp_sub_ = this->create_subscription<sensor_msgs::msg::Range>("robot/sensor/sharp/arm/raw", 10, 
        std::bind(&Sensor::arm_sharpCallback, this, std::placeholders::_1));
    right_ultrasonic_sub_ = this->create_subscription<sensor_msgs::msg::Range>("robot/sensor/ultrasonic/right/raw", 10, 
        std::bind(&Sensor::right_ultrasonicCallback, this, std::placeholders::_1));
    left_ultrasonic_sub_ = this->create_subscription<sensor_msgs::msg::Range>("robot/sensor/ultrasonic/left/raw", 10, 
        std::bind(&Sensor::left_ultrasonicCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan", 10, 
        std::bind(&Sensor::scanCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10,
        std::bind(&Sensor::odom_callback, this, std::placeholders::_1));

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    get_sensor_srv_ = this->create_service<robot_localization::srv::GetData>( "robot/sensor/filtered/distance", 
        std::bind(&Sensor::GetCallback, this, std::placeholders::_1, std::placeholders::_2));
    get_angle_srv_ = this->create_service<robot_localization::srv::GetAngle>( "robot/sensor/filtered/angle", 
        std::bind(&Sensor::GetAngleCallback, this, std::placeholders::_1, std::placeholders::_2));
    // linear_align_srv_ = this->create_service<robot_localization::srv::GetAngle>( "robot/sensor/filtered/angle", 
    //     std::bind(&Sensor::GetAngleCallback, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "sensor_node Started");

}

void Sensor::GetCallback(std::shared_ptr<robot_localization::srv::GetData::Request> request, std::shared_ptr<robot_localization::srv::GetData::Response> response) {
    std::string sensor = request->sensor;


    if     ( sensor == "sharp_right" )     { response->data = GetRightSharp(); }
    else if( sensor == "sharp_left" )      { response->data = GetLeftSharp(); }
    else if( sensor == "sharp_arm" )       { response->data = GetArmSharp(); }
    else if( sensor == "ultrasonic_right" ){ response->data = GetRightUS(); }
    else if( sensor == "ultrasonic_left" ) { response->data = GetLeftUS(); }
    else{ response->data = -1; }

    RCLCPP_INFO(this->get_logger(), "%s: %f", sensor.c_str(), response->data );
}

void Sensor::GetAngleCallback(std::shared_ptr<robot_localization::srv::GetAngle::Request> request, std::shared_ptr<robot_localization::srv::GetAngle::Response> response) {

    response->angle = get_angle(request->angle);
}

double Sensor::GetRightSharp(){ return sensor_mean( sharp_right_dist, 10 ); }
double Sensor::GetLeftSharp(){ return sensor_mean( sharp_left_dist, 10 ); }
double Sensor::GetArmSharp(){ return sensor_mean( sharp_arm_dist, 10 ); }
double Sensor::GetRightUS(){ return sensor_mean( us_right_dist, 10 ); }
double Sensor::GetLeftUS(){ return sensor_mean( us_left_dist, 10 ); }

float Sensor::sensor_mean( double & sensor_dist, int samples ){
    int count = 0;
    int count_out = 0;

    float average = 0;
    float prev_dist = 0;

    rclcpp::Rate rate(10);
    while ( count < samples && count_out < 30 ){

        float dist = sensor_dist;

        if( dist > 0.02 && dist < 10 && dist != 0 ){
            average += ( dist / samples);
            count++;
        }

        RCLCPP_INFO(this->get_logger(), "dist: %f", dist );


        count_out++;
        rate.sleep();
    }

    return average;
}

float Sensor::get_angle_wall( int sample ){

    float right = sensor_mean(sharp_right_dist, sample);
    float left  = sensor_mean(sharp_left_dist,  sample);

    float sensor_difference = right - left;
    float angle_diff = atan(sensor_difference / baseline_distance);
    angle_diff = angle_diff * (180.0 / M_PI);

    return angle_diff;
}

float Sensor::get_angle( float angle ){

    double angle_diff = get_angle_wall( 10 );

    double angle_wall = 0;

    angle_wall = Utils::straight_ang( angle );

    double minDiff = 0;
    for (int i = 0; i < 5; i++){
        double diff = abs( angle - (i * 90));
        if (i == 0 || ( diff < minDiff)){
            angle_wall = i * 90;
            minDiff = diff;
        }
    }
    float estimated_angle_degrees = angle_wall - angle_diff;
    estimated_angle_degrees = Utils::Quotient_Remainder( estimated_angle_degrees, 360 );

    return estimated_angle_degrees;
}

void Sensor::linear_align( float dist, std::string direction ){
    
    float sensor_dist = 0;
    int count = 0;
    int count_zero = 0;
    float prev_speed = 0;

    int des_ang = Utils::straight_ang( robot_position.theta );

    geometry_msgs::msg::Twist cmd;

    rclcpp::Rate rate(20);
    while( count < 5 ){

        if(       direction.compare( "front" ) == 0 ){
            sensor_dist = (( sharp_left_dist + sharp_right_dist ) / 2.0) / 100.0;
        }else if( direction.compare( "left" )  == 0 ){
            sensor_dist = right_scan;
        }else if( direction.compare( "right" ) == 0 ){
            sensor_dist = left_scan;
        }else if( direction.compare( "back" ) == 0 ){
            sensor_dist = front_scan;  
        }

        double linear_dist_offset = 0.075; // [m]
        double max_linear_speed   = 0.20;  // [m/s]
        double min_linear_speed   = 0.05;  // [m/s]
        float linear_tolerance    = 0.02;  // [m]

        double desired_v = (-(dist - sensor_dist) / linear_dist_offset) * max_linear_speed;
        desired_v =  std::max( std::min( desired_v, max_linear_speed ), -1 * max_linear_speed );
        if( abs(desired_v) < min_linear_speed ){
          desired_v > 0 ? desired_v = min_linear_speed : desired_v = -min_linear_speed; }

        if( abs((dist - sensor_dist)) < linear_tolerance ){ count++; }
        else if( sensor_dist > 0 ){ count = 0; }

        if( abs((dist - sensor_dist)) < linear_tolerance / 2.0 && sensor_dist != 0 ){ desired_v = 0; }

        if( sensor_dist <= 0 ){
            desired_v = prev_speed;
            count_zero++;
            count = 0;
        }else{
            count_zero = 0;
        }

        if( count_zero > 5 ){
            desired_v = -min_linear_speed;
        }

        if(       direction.compare( "front" ) == 0 ){
            cmd.linear.x = desired_v;
            cmd.linear.y  = 0;
        }else if( direction.compare( "left" )  == 0 ){
            cmd.linear.x = 0;
            cmd.linear.y  = desired_v;
        }else if( direction.compare( "right" ) == 0 ){
            cmd.linear.x = 0;
            cmd.linear.y  = -desired_v;
        }else if( direction.compare( "back" ) == 0 ){
            cmd.linear.x = -desired_v;
            cmd.linear.y = 0;
        }
        float th_diff = des_ang - robot_position.theta;

        if      ( th_diff < -180 ) { th_diff = th_diff + 360; }
        else if ( th_diff >  180 ) { th_diff = th_diff - 360; }

        double max_ang_speed = 0.75;         // rad/s
        double min_ang_speed = 0.25;         // rad/s
        double angular_dist_offset = 10.0;   // [degrees]
        double angular_tolerance = 1.5;

        double desired_vth = (th_diff / angular_dist_offset) * max_ang_speed; 
        desired_vth =  std::max(  std::min( desired_vth, max_ang_speed ), -1 * max_ang_speed );
        if( abs(desired_vth) < min_ang_speed ){
          desired_vth > 0 ? desired_vth = min_ang_speed : desired_vth = -min_ang_speed; }
        if( abs(th_diff) < angular_tolerance ){ desired_vth = 0; }

        cmd.angular.z  = desired_vth;

        prev_speed = desired_vth;

        cmd_vel_publisher_->publish(cmd);

        rate.sleep();
    }

    geometry_msgs::msg::Twist cmd_;
    cmd_vel_publisher_->publish(cmd_);
}

