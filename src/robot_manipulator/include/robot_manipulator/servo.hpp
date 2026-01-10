#ifndef SERVO
#define SERVO

#include "rclcpp/rclcpp.hpp"

#include <string.h>
#include <math.h>

#include "utils/srv/int32.hpp"

class Servo: public rclcpp::Node
{
    public:
        Servo();

    private:

        rclcpp::Client<utils::srv::Int32>::SharedPtr gripper_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr base_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr arm_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr elbow_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr wrist_c_;
        rclcpp::Client<utils::srv::Int32>::SharedPtr elevator_c_;

        rclcpp::Service<utils::srv::Int32>::SharedPtr gripper_s_;
        rclcpp::Service<utils::srv::Int32>::SharedPtr base_s_;
        rclcpp::Service<utils::srv::Int32>::SharedPtr arm_s_;
        rclcpp::Service<utils::srv::Int32>::SharedPtr elbow_s_;
        rclcpp::Service<utils::srv::Int32>::SharedPtr wrist_s_;
        rclcpp::Service<utils::srv::Int32>::SharedPtr elevator_s_;

        void slow_increment( rclcpp::Client<utils::srv::Int32>::SharedPtr & servo, int desired_ang, int & current_ang, int increment );

        void set_gripper( const std::shared_ptr<utils::srv::Int32::Request> request,
                                std::shared_ptr<utils::srv::Int32::Response> response);     
        void set_base( const std::shared_ptr<utils::srv::Int32::Request> request,
                             std::shared_ptr<utils::srv::Int32::Response> response);
        void set_arm( const std::shared_ptr<utils::srv::Int32::Request> request,
                            std::shared_ptr<utils::srv::Int32::Response> response);
        void set_elbow( const std::shared_ptr<utils::srv::Int32::Request> request,
                              std::shared_ptr<utils::srv::Int32::Response> response);
        void set_wrist( const std::shared_ptr<utils::srv::Int32::Request> request,
                              std::shared_ptr<utils::srv::Int32::Response> response);
        void set_elevator( const std::shared_ptr<utils::srv::Int32::Request> request,
                                 std::shared_ptr<utils::srv::Int32::Response> response);

        std::mutex state_mutex; 

        int gripper_ang = 0;
        int base_ang = 0;
        int arm_ang = 0;
        int elbow_ang = 0;
        int wrist_ang = 0;
        int elevator_ang = 0;

};

#endif  // SERVO