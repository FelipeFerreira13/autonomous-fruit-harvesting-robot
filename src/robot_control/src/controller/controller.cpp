#include "robot_control/controller/controller.hpp"

Controller::Controller(const std::string kinematics) : 
    Node("controller_node"), kinematics_(kinematics) {

    three_wheels_kim.R = wheel_radius_;
    three_wheels_kim.L = robot_radius_;
    three_wheels_kim.max_motor_speed_ = max_motor_speed_;

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 
        10, 
        std::bind(&Controller::cmdVelCallback, this, std::placeholders::_1));

    speed_client_ = this->create_client<studica_control::srv::SetTitanSpeed>("motor/set_motor_speed");

    RCLCPP_INFO(this->get_logger(), "Controller started");
}

void Controller::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {

    Twist2D twist{msg->linear.x, msg->linear.y, msg->angular.z};

    if( kinematics_ == "three_wheels" ){
        ThreeWheelsSpeeds wheel_vels = three_wheels_kim.inverse(twist);

        auto wheels = std::make_shared<studica_control::srv::SetTitanSpeed::Request>();
    
        wheels->motor = three_wheels_kim.l_;
        wheels->speed = wheel_vels.left;
        speed_client_->async_send_request( wheels );

        wheels->motor = three_wheels_kim.r_;
        wheels->speed = wheel_vels.right;
        speed_client_->async_send_request( wheels );
        
        wheels->motor = three_wheels_kim.b_;
        wheels->speed = wheel_vels.back;
        speed_client_->async_send_request( wheels );
    }
}

