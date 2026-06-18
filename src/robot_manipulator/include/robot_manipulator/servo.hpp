#ifndef SERVO
#define SERVO

#include "rclcpp/rclcpp.hpp"

#include <string.h>
#include <math.h>

#include "utils/UtilsGeneral.h"

#include "utils/srv/int32.hpp"

#include "robot_manipulator/msg/get_servo.hpp"
#include "robot_manipulator/srv/set_servo.hpp"

class Servo: public rclcpp::Node
{
    public:
        Servo();

    private:

        rclcpp::TimerBase::SharedPtr timer_;

        rclcpp::Client<utils::srv::Int32>::SharedPtr gripper_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr base_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr arm_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr elbow_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr wrist_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr elevator_c_;

        rclcpp::Publisher<robot_manipulator::msg::GetServo>::SharedPtr servo_state_pub_;

        rclcpp::Service<robot_manipulator::srv::SetServo>::SharedPtr servo_s_;

        double to_rad( double ang );
        void UpdateStates();

        void set_servo( const std::shared_ptr<robot_manipulator::srv::SetServo::Request> request,
                              std::shared_ptr<robot_manipulator::srv::SetServo::Response> response );

        void slow_increment( rclcpp::Client<utils::srv::Int32>::SharedPtr & servo, int desired_ang, int & current_ang, int increment );

        std::mutex state_mutex; 

        int gripper_ang = 0;
        int base_ang = 0;
        int arm_ang = 0;
        int elbow_ang = 0;
        int wrist_ang = 0;
        int elevator_ang = 0;

};

#endif  // SERVO