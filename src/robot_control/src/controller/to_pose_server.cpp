#include "robot_control/controller/to_pose_server.hpp"

ToPoseActionServer::ToPoseActionServer() : Node("to_pose_server")
{

  this->declare_parameter<float>("drive.linear_tolerance",      0);
  this->declare_parameter<float>("drive.angular_tolerance",     0);
  this->declare_parameter<float>("drive.linear_slowdown_dist",  0);
  this->declare_parameter<float>("drive.max_linear_speed",      0);
  this->declare_parameter<float>("drive.angular_slowdown_dist", 0);
  this->declare_parameter<float>("drive.max_ang_speed",         0);
  this->declare_parameter<float>("drive.min_ang_speed",         0);

  controller.linear_tolerance =      this->get_parameter("drive.linear_tolerance"     ).as_double();
  controller.angular_tolerance =     this->get_parameter("drive.angular_tolerance"    ).as_double();
  controller.linear_slowdown_dist =  this->get_parameter("drive.linear_slowdown_dist" ).as_double();
  controller.max_linear_speed =      this->get_parameter("drive.max_linear_speed"     ).as_double();
  controller.angular_slowdown_dist = this->get_parameter("drive.angular_slowdown_dist").as_double();
  controller.max_ang_speed =         this->get_parameter("drive.max_ang_speed"        ).as_double();
  controller.min_ang_speed =         this->get_parameter("drive.min_ang_speed"        ).as_double();

  action_server_ = rclcpp_action::create_server<ToPose>(
    this,
    "to_pose",
    std::bind(&ToPoseActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&ToPoseActionServer::handle_cancel, this, std::placeholders::_1),
    std::bind(&ToPoseActionServer::handle_accepted, this, std::placeholders::_1)
  );

  cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10,
    std::bind(&ToPoseActionServer::odom_callback, this, std::placeholders::_1)
  );

  cancel_srv_ = this->create_service<robot_control::srv::CancelToPose>("/to_pose/cancel", 
    std::bind(&ToPoseActionServer::cancel_action, this, std::placeholders::_1, std::placeholders::_2)
  );

  RCLCPP_INFO(this->get_logger(), "ToPose action server started");
}

ToPoseActionServer::~ToPoseActionServer() {}

void ToPoseActionServer::cancel_action(const std::shared_ptr<robot_control::srv::CancelToPose::Request> request,
                          std::shared_ptr<robot_control::srv::CancelToPose::Response> response)
{
  RCLCPP_INFO(this->get_logger(), "Cancel Server");

  std::lock_guard<std::mutex> lock(goal_mutex_);

  if (!active_goal_) {
    response->status = false;
    return;
  }

  // active_goal_->abort(result);
  response->status = true;
  abort_goal = true;
}

void ToPoseActionServer::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current.x     = msg->pose.pose.position.x;
  current.y     = msg->pose.pose.position.y;
  current.theta = tf2::getYaw(msg->pose.pose.orientation) * ( 180.0 / M_PI );
}
  
/* -------- Goal callback -------- */
rclcpp_action::GoalResponse ToPoseActionServer::handle_goal( const rclcpp_action::GoalUUID &, std::shared_ptr<const ToPose::Goal> goal)
{
  RCLCPP_INFO(this->get_logger(), "Received goal: x=%.2f y=%.2f theta=%.2f", goal->x, goal->y, goal->theta);

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

/* -------- Cancel callback -------- */
rclcpp_action::CancelResponse ToPoseActionServer::handle_cancel(const std::shared_ptr<GoalHandleToPose> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Goal canceled");
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

/* -------- Accepted callback -------- */
void ToPoseActionServer::handle_accepted(const std::shared_ptr<GoalHandleToPose> goal_handle)
{
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    active_goal_ = goal_handle;
  }
  std::thread{
    std::bind(&ToPoseActionServer::execute, this, std::placeholders::_1),
    goal_handle
  }.detach();
}

/* -------- Execute loop -------- */
void ToPoseActionServer::execute(const std::shared_ptr<GoalHandleToPose> goal_handle)
{
  rclcpp::Rate rate(25);

  Pose2D target{
    goal_handle->get_goal()->x,
    goal_handle->get_goal()->y,
    goal_handle->get_goal()->theta
  };

  bool goal_reached = false;

  auto feedback = std::make_shared<ToPose::Feedback>(); 
  auto result = std::make_shared<ToPose::Result> ();

  RCLCPP_INFO(this->get_logger(), "Executing \n");

  while (rclcpp::ok() && !goal_reached && !abort_goal) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      RCLCPP_INFO(this->get_logger(), "Goal canceled during execution");
      return;
    }

    geometry_msgs::msg::Twist cmd;
    cmd = controller.PositionDriver( current, target );

    goal_reached = controller.isZeroCmd(cmd);

    cmd_vel_publisher_->publish(cmd);

    feedback->goal_reached = goal_reached;
    goal_handle->publish_feedback(feedback);

    // RCLCPP_INFO(this->get_logger(), "vx=%.3f vy=%.3f vth=%.2f", cmd.linear.x, cmd.linear.y, cmd.angular.z);
    // RCLCPP_INFO(this->get_logger(), "Current  x=%.3f y=%.3f theta=%.2f", current.x, current.y, current.theta);

    rate.sleep();
  }

  geometry_msgs::msg::Twist cmd_;
  cmd_vel_publisher_->publish(cmd_);

  abort_goal = false;

  result->success = true;
  goal_handle->succeed(result);
  RCLCPP_INFO(this->get_logger(), "Goal reached");
}