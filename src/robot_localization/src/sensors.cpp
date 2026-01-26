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


    get_sensor_srv_ = this->create_service<robot_localization::srv::GetData>( "robot/sensor/filtered/distance", 
        std::bind(&Sensor::GetCallback, this, std::placeholders::_1, std::placeholders::_2));
    get_angle_srv_  = this->create_service<robot_localization::srv::GetAngle>( "robot/sensor/filtered/angle", 
        std::bind(&Sensor::GetAngleCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void Sensor::GetCallback(std::shared_ptr<robot_localization::srv::GetData::Request> request, std::shared_ptr<robot_localization::srv::GetData::Response> response) {
    std::string sensor = request->sensor;

    if     ( sensor == "sharp_right" )     { response->data = GetRightSharp(); }
    else if( sensor == "sharp_left" )      { response->data = GetLeftSharp(); }
    else if( sensor == "sharp_arm" )       { response->data = GetArmSharp(); }
    else if( sensor == "ultrasonic_right" ){ response->data = GetRightUS(); }
    else if( sensor == "ultrasonic_left" ) { response->data = GetLeftUS(); }
    else{ response->data = -1; }
}
void Sensor::GetAngleCallback(std::shared_ptr<robot_localization::srv::GetAngle::Request> request, std::shared_ptr<robot_localization::srv::GetAngle::Response> response) {

    response->angle = get_angle(request->angle);
}


double Sensor::GetRightSharp(){ return sensor_mean( sharp_right_dist, 5 ); }
double Sensor::GetLeftSharp(){ return sensor_mean( sharp_left_dist, 5 ); }
double Sensor::GetArmSharp(){ return sensor_mean( sharp_arm_dist, 5 ); }
double Sensor::GetRightUS(){ return sensor_mean( us_right_dist, 5 ); }
double Sensor::GetLeftUS(){ return sensor_mean( us_left_dist, 5 ); }

float Sensor::sensor_mean( double & sensor_dist, int samples ){
    int count = 0;

    float average = 0;
    float prev_dist = 0;

    rclcpp::Rate rate(20);
    while ( count < samples ){

        float dist = sensor_dist;

        if( dist > 0.02 && dist < 10 && dist != 0 ){
            average += ( dist / samples);
            count++;
        }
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

