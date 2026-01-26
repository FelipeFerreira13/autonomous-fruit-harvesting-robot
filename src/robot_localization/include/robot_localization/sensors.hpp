#ifndef SENSORS
#define SENSORS

#include "rclcpp/rclcpp.hpp"

#include <sensor_msgs/msg/range.hpp>

#include <robot_localization/srv/get_data.hpp>
#include <robot_localization/srv/get_angle.hpp>

#include <utils/UtilsGeneral.h>

#include <string.h>
#include <math.h>

class Sensor : public rclcpp::Node
{
    public:
        Sensor();
        ~Sensor(){ }

        double GetRightSharp();
        double GetLeftSharp();
        double GetArmSharp();

        double GetRightUS();
        double GetLeftUS();

        float sensor_mean( double & sensor_dist, int samples );

        float get_angle_wall( int sample );
        float get_angle( float angle);

        void right_sharpCallback(const sensor_msgs::msg::Range::SharedPtr msg){ sharp_right_dist = msg->range; }
        void left_sharpCallback(const sensor_msgs::msg::Range::SharedPtr msg){ sharp_left_dist = msg->range; }
        void arm_sharpCallback(const sensor_msgs::msg::Range::SharedPtr msg){ sharp_arm_dist = msg->range; }
        void right_ultrasonicCallback(const sensor_msgs::msg::Range::SharedPtr msg){ us_right_dist = msg->range; }
        void left_ultrasonicCallback(const sensor_msgs::msg::Range::SharedPtr msg){ us_left_dist = msg->range; }

        void GetCallback(std::shared_ptr<robot_localization::srv::GetData::Request> request, std::shared_ptr<robot_localization::srv::GetData::Response> response);
        void GetAngleCallback(std::shared_ptr<robot_localization::srv::GetAngle::Request> request, std::shared_ptr<robot_localization::srv::GetAngle::Response> response);

    private:
    
        rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr right_sharp_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr left_sharp_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr arm_sharp_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr right_ultrasonic_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr left_ultrasonic_sub_;

        rclcpp::Service<robot_localization::srv::GetData>::SharedPtr get_sensor_srv_;
        rclcpp::Service<robot_localization::srv::GetAngle>::SharedPtr get_angle_srv_;
        
        double cobra_l  = 0;
        double cobra_r  = 0;
        double cobra_cl = 0;
        double cobra_cr = 0;

        double sharp_right_dist = 0;
        double sharp_left_dist  = 0;
        double sharp_arm_dist   = 0;

        double us_right_dist = 0;
        double us_left_dist  = 0;

        const double baseline_distance = 24;

};

#endif