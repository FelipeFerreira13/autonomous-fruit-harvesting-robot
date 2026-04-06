#ifndef OMS
#define OMS

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_action/rclcpp_action.hpp>

#include <string.h>
#include <math.h>

#include <control_toolbox/pid.hpp>

#include "utils/UtilsGeneral.h"
#include "utils/srv/float32.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#include "robot_control/srv/set_speed.hpp"

#include "robot_manipulator/action/oms_command.hpp"


using OmsCommand = robot_manipulator::action::OmsCommand;
using GoalHandleOms = rclcpp_action::ServerGoalHandle<OmsCommand>;

class Oms: public rclcpp::Node
{
    public:
        Oms();

        rclcpp_action::GoalResponse handle_goal( const rclcpp_action::GoalUUID &, std::shared_ptr<const OmsCommand::Goal> goal);
        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleOms>);
        void handle_accepted(const std::shared_ptr<GoalHandleOms> goal_handle);

        void execute(const std::shared_ptr<GoalHandleOms> goal_handle);

        void oms_drive( const std::shared_ptr<GoalHandleOms> goal_handle,
                              std::shared_ptr<OmsCommand::Result> result );

        void oms_reset( const std::shared_ptr<GoalHandleOms> goal_handle,
                              std::shared_ptr<OmsCommand::Result> result);

        void set_gripper( int ang );
        void set_base( int ang );
        void set_arm( int ang );
        void set_elbow( int ang );
        void set_wrist( int ang );

        void set_elevator( int direction );

        void encCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) { 
            std::lock_guard<std::mutex> lock(state_mutex);
            elevator_encoder = msg->data[e_]; 
        }
        void limit_high_Callback(const std_msgs::msg::Bool::SharedPtr msg){ 
            std::lock_guard<std::mutex> lock(state_mutex);
            limit_high_state = msg->data; 
        }
        void limit_low_Callback(const std_msgs::msg::Bool::SharedPtr msg){ 
            std::lock_guard<std::mutex> lock(state_mutex);
            limit_low_state = msg->data; 
        }
        void stop_Callback(const std_msgs::msg::Bool::SharedPtr msg){ 
            std::lock_guard<std::mutex> lock(state_mutex);
            stop_state = msg->data; 
        }



    private:

        std::mutex state_mutex; 

        rclcpp::Service<utils::srv::Float32>::SharedPtr oms_driver_srv_;
        rclcpp::Service<utils::srv::Float32>::SharedPtr reset_srv_;

        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr height_pub_;

        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr enc_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr limit_high_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr limit_low_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_button_sub_;

        rclcpp::Client<robot_control::srv::SetSpeed>::SharedPtr speed_client_;

        rclcpp_action::Server<OmsCommand>::SharedPtr action_server_;

        double height = 1000;         // OMS height [cm]

        double low_height  = 22;     // [cm]
        double high_height = 50;     // [cm]

        bool limit_high_state = true;
        bool limit_low_state  = true;

        bool stop_state;

        double tolerance  = 1.0;     // [cm]
        double pinionRadius = 1.25;  // Pinion's radius [cm]
        double max_speed = 8;       // [cm/s]
        double gear_ratio = 1.0/2.0;

        int e_ = 0;
        int elevator_encoder = 0;

        double ticks_per_rotation_ = 1464;

        double max_motor_speed_ = 15;   // [cm/s]
        
        control_toolbox::Pid pid;

};

#endif  // OMS