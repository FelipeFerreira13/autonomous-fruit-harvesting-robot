#ifndef CONTROLLER
#define CONTROLLER

#include <vector>

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "robot_control/kinematics/three_wheels_kinematics.hpp"
#include "robot_control/odometry/odometry.hpp"

#include "robot_control/srv/set_speed.hpp"
#include "robot_control/srv/get_encoder.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"


class Controller : public rclcpp::Node {
public:
    Controller( const std::string kinematics );
    ~Controller(){}

private:
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void encCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
    void publish_odometry();

    void stop_Callback(const std_msgs::msg::Bool::SharedPtr msg){ 
        stop_state = msg->data; 
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr enc_sub_; 
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_button_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
    rclcpp::Client<robot_control::srv::SetSpeed>::SharedPtr speed_client_;

    rclcpp::TimerBase::SharedPtr timer_;


    std::string kinematics_;

    ThreeWheeledKimematics three_wheels_kim;

    std::vector<int> enc = {0,0,0,0};
    std::vector<int> previous_encoder = {0,0,0,0};

    double previous_time = this->now().seconds();

    bool stop_state = true;

};

#endif  // CONTROLLER
