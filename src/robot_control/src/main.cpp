#include "rclcpp/rclcpp.hpp"

// Include your nodes
#include "robot_control/controller/to_pose_server.hpp"
#include "robot_control/controller/controller.hpp"
#include "robot_control/odometry/odometry.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Create executor
  rclcpp::executors::MultiThreadedExecutor executor;

  // Create nodes
  auto to_pose_server = std::make_shared<ToPoseActionServer>();
  auto controller     = std::make_shared<Controller>( "three_wheels" );
  auto odometry       = std::make_shared<Odometry>  ();

  // Add nodes to executor
  executor.add_node(to_pose_server);
  executor.add_node(controller);
  executor.add_node(odometry);

  RCLCPP_INFO(rclcpp::get_logger("robot_control"), "Robot control nodes started");

  // Spin all nodes
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
