#ifndef TO_POSE
#define TO_POSE

#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <tf2/utils.hpp>

#include "robot_control/action/to_pose.hpp"
#include "robot_control/controller/position_controller.hpp"
#include "robot_control/srv/cancel_to_pose.hpp"

using ToPose = robot_control::action::ToPose;
using GoalHandleToPose = rclcpp_action::ServerGoalHandle<ToPose>;

class ToPoseActionServer : public rclcpp::Node
{
public:
  ToPoseActionServer();
  ~ToPoseActionServer();

private:
  
  PositionController controller;

  bool abort_goal = false;

  std::mutex goal_mutex_;
  std::shared_ptr<GoalHandleToPose> active_goal_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp::Service<robot_control::srv::CancelToPose>::SharedPtr cancel_srv_;

  rclcpp_action::Server<ToPose>::SharedPtr action_server_;

  Pose2D current;

  void cancel_action(const std::shared_ptr<robot_control::srv::CancelToPose::Request> request,
                           std::shared_ptr<robot_control::srv::CancelToPose::Response> response);

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    
  rclcpp_action::GoalResponse handle_goal( const rclcpp_action::GoalUUID &, std::shared_ptr<const ToPose::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleToPose> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleToPose> goal_handle);
  void execute(const std::shared_ptr<GoalHandleToPose> goal_handle);

};

#endif // TO_POSE
