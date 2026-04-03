cmake_minimum_required(VERSION 3.8)
project(robot_joints)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robot_manipulator REQUIRED)

# --------------------------------------------------
# Main executable
# --------------------------------------------------
add_executable(main src/main.cpp)

ament_target_dependencies(main 
  rclcpp
  robot_manipulator
)


install(
  DIRECTORY include/
  DESTINATION include
)

# Install the executable separately
install(
  TARGETS main
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  sensor_msgs
  geometry_msgs
  robot_manipulator
)

ament_package()

