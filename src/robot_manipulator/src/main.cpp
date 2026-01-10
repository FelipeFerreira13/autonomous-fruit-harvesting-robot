#include "rclcpp/rclcpp.hpp"

#include "robot_manipulator/oms.hpp"
#include "robot_manipulator/servo.hpp"


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Create executor
  rclcpp::executors::MultiThreadedExecutor executor;

  // Create nodes
  auto oms = std::make_shared<Oms>();
  auto servo = std::make_shared<Servo>();

  // Add nodes to executor
  executor.add_node(oms);
  executor.add_node(servo);

  RCLCPP_INFO(rclcpp::get_logger("robot_manipulator"), "Manipulador Node");

  // Spin all nodes
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
