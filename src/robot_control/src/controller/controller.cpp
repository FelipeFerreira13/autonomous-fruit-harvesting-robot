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

    previous_time_cmd  = this->now().seconds();
    previous_time_odom = this->now().seconds();

    pid_wheels.resize(4);
    wheels_cmd.resize(4);

    if( kinematics_ == "three_wheels" ){
        for (int i=0; i<4; i++) { pid_wheels[i].initPid(1.0, 0.5, 0.0, 1.0, -1.0); }
    }

    RCLCPP_INFO(this->get_logger(), "Controller started using %s kinematics", kinematics_.c_str());
}

void Controller::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {

    double current_time = this->now().seconds();
    double dt = current_time - previous_time_cmd;
    previous_time_cmd = current_time;

    RCLCPP_INFO(this->get_logger(), "vx=%.3f vy=%.3f vth=%.2f dt=%.2f", msg->linear.x, msg->linear.y, msg->angular.z, dt);

    if (dt < 0.0001 || dt > 0.5) return;

    Twist2D twist{msg->linear.x, msg->linear.y, msg->angular.z};

    bool stop_motors = false;
    if( !stop_state || ( twist.vx == 0 && twist.vy == 0 && twist.omega == 0 ) ){ 
        twist.vx = 0; twist.vy = 0; twist.omega = 0;
        for( auto & c : pid_wheels ){ c.reset(); }
        stop_motors = true;
    }

    if( kinematics_ == "three_wheels" ){
        ThreeWheelsSpeeds wheel_vels = three_wheels_kim.inverse(twist);

        double error_l = wheel_vels.left  - three_wheels_vel.left;
        double error_r = wheel_vels.right - three_wheels_vel.right;
        double error_b = wheel_vels.back  - three_wheels_vel.back;

        wheels_cmd[three_wheels_kim.l_] = pid_wheels[three_wheels_kim.l_].computeCommand( error_l, (uint64_t )(dt * 1e9) );
        wheels_cmd[three_wheels_kim.r_] = pid_wheels[three_wheels_kim.r_].computeCommand( error_r, (uint64_t )(dt * 1e9) );
        wheels_cmd[three_wheels_kim.b_] = pid_wheels[three_wheels_kim.b_].computeCommand( error_b, (uint64_t )(dt * 1e9) );

        RCLCPP_INFO(this->get_logger(), "d_l=%.3f c_l=%.3f pid=%.3f dt=%.3f", wheel_vels.back, three_wheels_vel.back, wheels_cmd[three_wheels_kim.b_], dt);

        if( stop_motors ){ 
            wheels_cmd[three_wheels_kim.l_] = 0;
            wheels_cmd[three_wheels_kim.r_] = 0;
            wheels_cmd[three_wheels_kim.b_] = 0;
        }
        
        auto wheels = std::make_shared<robot_control::srv::SetSpeed::Request>();
    
        wheels->motor = three_wheels_kim.l_;
        wheels->speed = wheels_cmd[three_wheels_kim.l_];
        speed_client_->async_send_request( wheels );

        wheels->motor = three_wheels_kim.r_;
        wheels->speed = wheels_cmd[three_wheels_kim.r_];
        speed_client_->async_send_request( wheels );
        
        wheels->motor = three_wheels_kim.b_;
        wheels->speed = wheels_cmd[three_wheels_kim.b_];
        speed_client_->async_send_request( wheels );
    }
}

void Controller::publish_odometry() {

    double current_time = this->now().seconds();
    double dt = current_time - previous_time_odom;
    previous_time_odom = current_time;

    if (dt < 0.0001 || dt > 0.5) return;

    if( kinematics_ == "three_wheels" ){
        three_wheels_vel.left  = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.l_] - previous_encoder[three_wheels_kim.l_], dt);
        three_wheels_vel.right = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.r_] - previous_encoder[three_wheels_kim.r_], dt);
        three_wheels_vel.back  = three_wheels_kim.WheelSpeed(enc[three_wheels_kim.b_] - previous_encoder[three_wheels_kim.b_], dt);

        Twist2D twist = three_wheels_kim.forward( three_wheels_vel.left, three_wheels_vel.right, three_wheels_vel.back );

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