#ifndef CORE
#define CORE

#include <string>
#include <memory>
#include <thread>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_action/rclcpp_action.hpp>

#include "utils/UtilsGeneral.h"

#include <std_msgs/msg/bool.hpp>

#include "nav2_msgs/action/navigate_to_pose.hpp"

#include "sensor_msgs/msg/joint_state.hpp"

#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

#include "robot_control/controller/to_pose_server.hpp"
#include "robot_control/action/to_pose.hpp"

#include "robot_localization/srv/sensor_driver.hpp"
#include "robot_localization/srv/get_data.hpp"
#include "robot_localization/action/sensor_command.hpp"

#include "robot_manipulator/action/oms_command.hpp"
#include "robot_manipulator/srv/set_servo.hpp"
#include "arm_moveit_control/action/move_to_pose.hpp"

#include "utils/srv/pose.hpp"


using NavigateToPose = nav2_msgs::action::NavigateToPose;

using ToPose = robot_control::action::ToPose;
using MoveToPose = arm_moveit_control::action::MoveToPose;
using OmsCommand = robot_manipulator::action::OmsCommand;
using SensorCommand = robot_localization::action::SensorCommand;


class Core : public rclcpp::Node {
    public:
        Core(const std::string execute);
        ~Core(){};

        void run();

    private:

        std::string execute_ = "";

        std::thread run_thread_;
 
        rclcpp::TimerBase::SharedPtr timer_;

        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;

        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joints_pub_;

        rclcpp_action::Client<ToPose>::SharedPtr to_pose_c_;
        rclcpp_action::Client<MoveToPose>::SharedPtr arm_pose_c_;
        rclcpp_action::Client<OmsCommand>::SharedPtr oms_driver_c_;
        rclcpp_action::Client<SensorCommand>::SharedPtr sensor_c_;
        rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_goal_c_;

        rclcpp::Client<robot_localization::srv::SensorDriver>::SharedPtr linear_align_c_;
        rclcpp::Client<robot_localization::srv::GetData>::SharedPtr get_sensor_c_;
        rclcpp::Client<utils::srv::Pose>::SharedPtr set_position_c_;
        rclcpp::Client<robot_manipulator::srv::SetServo>::SharedPtr set_servo_c_;


        void JointCallback(const sensor_msgs::msg::JointState::SharedPtr msg);


        void StartButtonCallback(const std_msgs::msg::Bool::SharedPtr msg){ 
            
            RCLCPP_INFO(this->get_logger(), "Start Button: %i", msg->data);

            if (msg->data){
                std::lock_guard<std::mutex> lock(start_mutex_);
                start_button_state = true;
                start_cv_.notify_one();
            }
        }

        template<typename ActionT>
        typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult wait_for_action( typename rclcpp_action::Client<ActionT>::SharedPtr & client, typename ActionT::Goal goal );

        void delay( int time ){ std::this_thread::sleep_for( std::chrono::milliseconds(time) ); }
        void position_driver( double x, double y, double th );
        // Position in meters in the arm action server's target frame; angles in radians.
        bool move_arm_to_pose(double x, double y, double z, double roll, double pitch, double yaw);
        void navigate_to_pose( double x, double y, double th );
        void oms_driver( double height );
        void oms_reset( double direction );
        void linear_align( double dist, std::string direction );
        void set_position( double x, double y, double th );
        void start_button();
        double get_sensor( std::string sensor );
        void set_servo( std::string servo, double angle );

        double SB(); 
        double SBL();
        double SBR();
        double SL();
        double SR();
        double SF();

        void main_task();

        bool use_sim_time = false;

        std::mutex start_mutex_;
        std::condition_variable start_cv_;
        bool start_button_state = true;

        double sensor_offset_back = 0.10;
        double sensor_offset_back_right = 0.0;
        double sensor_offset_back_left = 0.0;
        double sensor_offset_front = 0.10;
        double sensor_offset_left = 0.10;
        double sensor_offset_right = 0.10;

        double tower_joint_ = 0.0;
        double elev_joint_ = 0.35;
        double arm_joint_ = 0.0;

        enum ARM{ ARM_EXTEND = 0, ARM_RETRACTED = 300 };
        enum TOWER{ TOWER_RIGHT = 270, TOWER_FRONT = 0, TOWER_LEFT = 90 };

};



#endif  // CORE
