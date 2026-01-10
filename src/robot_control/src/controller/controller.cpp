#include "robot_control/controller/controller.hpp"

Controller::Controller(const std::string kinematics) : 
    Node("controller_node"), kinematics_(kinematics) {

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, 
        std::bind(&Controller::cmdVelCallback, this, std::placeholders::_1));

    enc_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>("motor/get_encoder", 10, 
        std::bind(&Controller::encCallback, this, std::placeholders::_1));

    stop_button_sub_  = this->create_subscription<std_msgs::msg::Bool>("/robot/button/stop", 10, 
        std::bind(&Controller::stop_Callback, this, std::placeholders::_1));

    twist_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("robot/twist", 10);

    speed_client_   = this->create_client<robot_control::srv::SetSpeed>  ("motor/set_motor_speed");

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&Controller::publish_odometry, this));

    previous_time = this->now().seconds();

    RCLCPP_INFO(this->get_logger(), "Controller started using %s kinematics", kinematics_.c_str());
}

void Controller::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {

    Twist2D twist{msg->linear.x, msg->linear.y, msg->angular.z};

    if( !stop_state ){
        twist.vx = 0; twist.vy = 0; twist.omega = 0;
    }

    if( kinematics_ == "three_wheels" ){
        ThreeWheelsSpeeds wheel_vels = three_wheels_kim.inverse(twist);

        auto wheels = std::make_shared<robot_control::srv::SetSpeed::Request>();
    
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

void Controller::publish_odometry() {

    double current_time = this->now().seconds();
    double dt = current_time - previous_time;
    previous_time = current_time;

    if (dt < 0.0001) return;

    if( kinematics_ == "three_wheels" ){
        double left_vel  = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.l_] - previous_encoder[three_wheels_kim.l_], dt);
        double right_vel = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.r_] - previous_encoder[three_wheels_kim.r_], dt);
        double back_vel  = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.b_] - previous_encoder[three_wheels_kim.b_], dt);

        Twist2D twist = three_wheels_kim.forward( left_vel, right_vel, back_vel );

        geometry_msgs::msg::Twist robot_twist;
        robot_twist.linear.x = twist.vx;
        robot_twist.linear.y = twist.vy;
        robot_twist.angular.z = twist.omega;

        twist_pub_->publish( robot_twist );

    }

    for (int i=0; i<4; i++) { previous_encoder[i] = enc[i]; }
}

void Controller::encCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    for (int i=0; i<4; i++) { enc[i] = msg->data[i]; }
}