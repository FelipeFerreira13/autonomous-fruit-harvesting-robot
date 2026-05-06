#include "robot_manipulator/servo.hpp"

Servo::Servo() : Node("servo_node") {

    gripper_c_  = this->create_client<utils::srv::Int32>( "/servo/gripper/set_servo_angle" );
    base_c_     = this->create_client<utils::srv::Int32>( "/servo/base/set_servo_angle"    );
    arm_c_      = this->create_client<utils::srv::Int32>( "/servo/arm/set_servo_angle"     );
    elbow_c_    = this->create_client<utils::srv::Int32>( "/servo/elbow/set_servo_angle"   );
    wrist_c_    = this->create_client<utils::srv::Int32>( "/servo/wrist/set_servo_angle"   );
    elevator_c_ = this->create_client<utils::srv::Int32>( "/servo/elevator/set_servo_angle");

    servo_state_pub_ = this->create_publisher<robot_manipulator::msg::GetServo>( "/robot/servo/state", 10);

    servo_s_  = this->create_service<robot_manipulator::srv::SetServo>( "/robot/servo/set",
        std::bind(&Servo::set_servo, this, std::placeholders::_1, std::placeholders::_2));

    timer_ = this->create_wall_timer( 
        std::chrono::milliseconds(100), 
        std::bind(&Servo::UpdateStates, this));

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

void Servo::set_servo( const std::shared_ptr<robot_manipulator::srv::SetServo::Request> request,
                             std::shared_ptr<robot_manipulator::srv::SetServo::Response> response ){

    std::string servo = request->servo;
    int angle = request->angle;

    RCLCPP_INFO(this->get_logger(), "Set %s to %i", servo.c_str(), angle);

    if     ( servo == "elevator" ){ slow_increment( elevator_c_, angle, elevator_ang, 2 ); }
    else if( servo == "gripper" ) { slow_increment( gripper_c_, angle, gripper_ang, 2 );   }
    else if( servo == "elbow" )   { slow_increment( elbow_c_, angle, elbow_ang, 2 );       }
    else if( servo == "wrist" )   { slow_increment( wrist_c_, angle, wrist_ang, 2 );       }
    else if( servo == "base" )    { slow_increment( base_c_, Utils::close_angle( angle ), base_ang, 5 );         }
    else if( servo == "arm" )     { slow_increment( arm_c_, angle, arm_ang, 8 );           }

    response->status = true;
}

void Servo::UpdateStates(){
    robot_manipulator::msg::GetServo msg;

    msg.servo = {
        "elevator",
        "gripper",
        "elbow",
        "wrist",
        "base",
        "arm",
    };

    msg.angle = {
        to_rad(elevator_ang),
        to_rad(gripper_ang),
        to_rad(elbow_ang),
        to_rad(wrist_ang),
        to_rad(base_ang),
        to_rad(arm_ang)
    };

    servo_state_pub_->publish( msg );
}

double Servo::to_rad( double ang ){
    return ( ( ang / 180.0 ) * M_PI ) - M_PI;
}
