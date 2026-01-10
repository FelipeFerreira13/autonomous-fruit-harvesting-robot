#ifndef CORE
#define CORE

#include <string>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_action/rclcpp_action.hpp>

#include "robot_control/controller/to_pose_server.hpp"

#include "robot_control/action/to_pose.hpp"
#include "robot_manipulator/action/oms_command.hpp"


using ToPose = robot_control::action::ToPose;
using OmsCommand = robot_manipulator::action::OmsCommand;

class Core : public rclcpp::Node {
    public:
        Core(const std::string execute);
        ~Core(){};

        void run();

    private:
        std::string execute_ = "";

        std::thread run_thread_;

        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp_action::Client<ToPose>::SharedPtr to_pose_c_;
        rclcpp_action::Client<OmsCommand>::SharedPtr oms_driver_c_;

        template<typename ActionT>
        void wait_for_action( typename rclcpp_action::Client<ActionT>::SharedPtr & client, typename ActionT::Goal goal );

        void delay( int time ){ std::this_thread::sleep_for( std::chrono::milliseconds(time) ); }
        void position_driver( double x, double y, double th );
        void oms_driver( double height );
        void oms_reset( double direction );


        void main_task();

};



#endif  // CORE
