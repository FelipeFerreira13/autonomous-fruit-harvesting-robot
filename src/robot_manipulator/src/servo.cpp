#include "robot_manipulator/servo.hpp"

Servo::Servo() : Node("servo_node") {

    gripper_c_  = this->create_client<utils::srv::Int32>( "/servo/gripper/set_servo_angle" );
    base_c_     = this->create_client<utils::srv::Int32>( "/servo/base/set_servo_angle"    );
    arm_c_      = this->create_client<utils::srv::Int32>( "/servo/arm/set_servo_angle"     );
    elbow_c_    = this->create_client<utils::srv::Int32>( "/servo/elbow/set_servo_angle"   );
    wrist_c_    = this->create_client<utils::srv::Int32>( "/servo/wrist/set_servo_angle"   );
    elevator_c_ = this->create_client<utils::srv::Int32>( "/servo/elevator/set_servo_angle");

    gripper_s_  = this->create_service<utils::srv::Int32>( "/robot/servo/gripper",
        std::bind(&Servo::set_gripper, this, std::placeholders::_1, std::placeholders::_2));
    base_s_     = this->create_service<utils::srv::Int32>( "/robot/servo/base",
        std::bind(&Servo::set_base, this, std::placeholders::_1, std::placeholders::_2));
    arm_s_      = this->create_service<utils::srv::Int32>( "/robot/servo/arm",
        std::bind(&Servo::set_arm, this, std::placeholders::_1, std::placeholders::_2));
    elbow_s_    = this->create_service<utils::srv::Int32>( "/robot/servo/elbow",
        std::bind(&Servo::set_elbow, this, std::placeholders::_1, std::placeholders::_2));
    wrist_s_    = this->create_service<utils::srv::Int32>( "/robot/servo/wrist",
        std::bind(&Servo::set_wrist, this, std::placeholders::_1, std::placeholders::_2));
    elevator_s_ = this->create_service<utils::srv::Int32>( "/robot/servo/elevator",
        std::bind(&Servo::set_elevator, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Servo action server ready");
}

void Servo::slow_increment( rclcpp::Client<utils::srv::Int32>::SharedPtr & servo, int desired_ang, int & current_ang, int increment ){

    int ang = 0;

    auto srv = std::make_shared<utils::srv::Int32::Request>();

    rclcpp::Rate rate(20);
    for ( int i = 0; i <= std::abs( desired_ang - current_ang ) / increment; i++ ){
        if( desired_ang > current_ang){
            ang = current_ang + (i * increment);
        }else{
            ang = current_ang - (i * increment);
        }
        srv->data = ang;
        servo->async_send_request( srv );
        rate.sleep();
        RCLCPP_INFO(this->get_logger(), "Angle: %i", ang);
    }
    srv->data = desired_ang;
    servo->async_send_request( srv );
    current_ang = desired_ang;
}

void Servo::set_gripper( const std::shared_ptr<utils::srv::Int32::Request> request,
                               std::shared_ptr<utils::srv::Int32::Response> response) {

    auto srv = std::make_shared<utils::srv::Int32::Request>();
    srv->data = request->data;
    gripper_c_->async_send_request( srv );
    response->status = true;
}

void Servo::set_base( const std::shared_ptr<utils::srv::Int32::Request> request,
                            std::shared_ptr<utils::srv::Int32::Response> response) {    
    slow_increment( base_c_, request->data, base_ang, 2 );
    response->status = true;
}

void Servo::set_arm( const std::shared_ptr<utils::srv::Int32::Request> request,
                           std::shared_ptr<utils::srv::Int32::Response> response) {    
    slow_increment( arm_c_, request->data, arm_ang, 2 );
    response->status = true;
}

void Servo::set_elbow( const std::shared_ptr<utils::srv::Int32::Request> request,
                           std::shared_ptr<utils::srv::Int32::Response> response) {    
    slow_increment( elbow_c_, request->data, elbow_ang, 2 );
    response->status = true;
}

void Servo::set_wrist( const std::shared_ptr<utils::srv::Int32::Request> request,
                           std::shared_ptr<utils::srv::Int32::Response> response) {    
    slow_increment( wrist_c_, request->data, wrist_ang, 2 );
    response->status = true;
}

void Servo::set_elevator( const std::shared_ptr<utils::srv::Int32::Request> request,
                           std::shared_ptr<utils::srv::Int32::Response> response) {    
    slow_increment( elevator_c_, request->data, elevator_ang, 2 );
    response->status = true;
}