#include "rclcpp/rclcpp.hpp"

// Include your nodes
#include "robot_control/controller/to_pose_server.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Create executor
  rclcpp::executors::MultiThreadedExecutor executor;

  // Create nodes
  auto to_pose_server = std::make_shared<ToPoseActionServer>();
  // Add nodes to executor
  executor.add_node(to_pose_server);

  // Spin all nodes
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
