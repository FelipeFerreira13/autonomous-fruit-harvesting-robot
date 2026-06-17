#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/pose.hpp"
#include "tf2/LinearMath/Quaternion.h"

#include "moveit/move_group_interface/move_group_interface.h"

#include "arm_moveit_control/action/move_to_pose.hpp"

class MoveItActionServer : public rclcpp::Node
{
public:
  using MoveToPose = arm_moveit_control::action::MoveToPose;
  using GoalHandleMoveToPose = rclcpp_action::ServerGoalHandle<MoveToPose>;

  MoveItActionServer()
  : Node("moveit_action_server")
  {
    action_server_ = rclcpp_action::create_server<MoveToPose>(
      this,
      "move_to_pose",
      std::bind(&MoveItActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&MoveItActionServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&MoveItActionServer::handle_accepted, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "MoveIt action server started.");
  }

private:
  rclcpp_action::Server<MoveToPose>::SharedPtr action_server_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MoveToPose::Goal> goal)
  {
    (void)uuid;

    RCLCPP_INFO(
      this->get_logger(),
      "Received goal: x=%.3f y=%.3f z=%.3f roll=%.3f pitch=%.3f yaw=%.3f",
      goal->x,
      goal->y,
      goal->z,
      goal->roll,
      goal->pitch,
      goal->yaw
    );

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
  {
    (void)goal_handle;

    RCLCPP_WARN(this->get_logger(), "Cancel request received.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
  {
    std::thread{
      std::bind(&MoveItActionServer::execute, this, std::placeholders::_1),
      goal_handle
    }.detach();
  }

  void execute(const std::shared_ptr<GoalHandleMoveToPose> goal_handle)
  {
    const auto goal = goal_handle->get_goal();

    auto feedback = std::make_shared<MoveToPose::Feedback>();
    auto result = std::make_shared<MoveToPose::Result>();

    feedback->status = "Initializing MoveIt interface";
    goal_handle->publish_feedback(feedback);

    static const std::string PLANNING_GROUP = "arm_group";

    moveit::planning_interface::MoveGroupInterface move_group(
      shared_from_this(),
      PLANNING_GROUP
    );

    move_group.setPlanningTime(10.0);
    move_group.setMaxVelocityScalingFactor(0.3);
    move_group.setMaxAccelerationScalingFactor(0.3);

    geometry_msgs::msg::Pose target_pose;

    target_pose.position.x = goal->x;
    target_pose.position.y = goal->y;
    target_pose.position.z = goal->z;

    tf2::Quaternion q;
    q.setRPY(goal->roll, goal->pitch, goal->yaw);
    q.normalize();

    target_pose.orientation.x = q.x();
    target_pose.orientation.y = q.y();
    target_pose.orientation.z = q.z();
    target_pose.orientation.w = q.w();

    feedback->status = "Setting target pose";
    goal_handle->publish_feedback(feedback);

    move_group.setPoseTarget(target_pose);

    feedback->status = "Planning trajectory";
    goal_handle->publish_feedback(feedback);

    moveit::planning_interface::MoveGroupInterface::Plan plan;

    bool plan_success =
      static_cast<bool>(move_group.plan(plan));

    if (goal_handle->is_canceling()) {
      result->success = false;
      result->message = "Goal canceled before execution";
      goal_handle->canceled(result);
      RCLCPP_WARN(this->get_logger(), "Goal canceled.");
      return;
    }

    if (!plan_success) {
      result->success = false;
      result->message = "Planning failed. Target pose may be unreachable.";
      goal_handle->abort(result);
      RCLCPP_ERROR(this->get_logger(), "Planning failed.");
      return;
    }

    feedback->status = "Executing trajectory";
    goal_handle->publish_feedback(feedback);

    auto execute_result = move_group.execute(plan);

    if (execute_result == moveit::core::MoveItErrorCode::SUCCESS) {
      result->success = true;
      result->message = "Motion completed successfully";
      goal_handle->succeed(result);
      RCLCPP_INFO(this->get_logger(), "Motion completed successfully.");
    } else {
      result->success = false;
      result->message = "Execution failed";
      goal_handle->abort(result);
      RCLCPP_ERROR(this->get_logger(), "Execution failed.");
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<MoveItActionServer>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}