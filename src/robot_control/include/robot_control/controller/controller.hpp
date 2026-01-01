#ifndef CONTROLLER
#define CONTROLLER

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "robot_control/kinematics/three_wheels_kinematics.hpp"

#include "studica_control/srv/set_titan_speed.hpp"


class Controller : public rclcpp::Node {
public:
    Controller( const std::string kinematics );

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Client<studica_control::srv::SetTitanSpeed>::SharedPtr speed_client_;


    std::string kinematics_;

    double wheel_radius_ = 0.051;
    double robot_radius_ = 0.2;
    double max_motor_speed_ = 0.7;

    ThreeWheeledKimematics three_wheels_kim;

};

#endif  // CONTROLLERc
