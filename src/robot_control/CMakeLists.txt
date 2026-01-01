cmake_minimum_required(VERSION 3.8)
project(robot_control)

# --------------------------------------------------
# Compiler options
# --------------------------------------------------
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------------------------------------
# Dependencies
# --------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(control_toolbox REQUIRED)
find_package(utils REQUIRED)
find_package(studica_control REQUIRED)



# --------------------------------------------------
# Action generation
# --------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/CancelToPose.srv"
  "action/ToPose.action"
  DEPENDENCIES geometry_msgs
)

# --------------------------------------------------
# Controller library
# --------------------------------------------------
add_library(position_controller
  src/controller/position_controller.cpp
)

target_include_directories(position_controller
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(position_controller
  rclcpp
  geometry_msgs
  utils
)

# --------------------------------------------------
# Three Wheeled library
# --------------------------------------------------
add_library(three_wheels_kinematics
  src/kinematics/three_wheels_kinematics.cpp
)

target_include_directories(three_wheels_kinematics
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(three_wheels_kinematics
  rclcpp
  geometry_msgs
  utils
)

# --------------------------------------------------
# Controller executable
# --------------------------------------------------
add_library(controller src/controller/controller.cpp)

target_link_libraries(controller
  position_controller
  three_wheels_kinematics
)

ament_target_dependencies(controller 
  rclcpp 
  std_msgs
  geometry_msgs
  utils
  studica_control
)

# --------------------------------------------------
# Action server executable
# --------------------------------------------------
add_library(to_pose_server
  src/controller/to_pose_server.cpp
)

target_include_directories(to_pose_server
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(to_pose_server
  position_controller
)

ament_target_dependencies(to_pose_server
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  utils
)

# Ensure action interfaces are available
rosidl_target_interfaces(to_pose_server
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# --------------------------------------------------
# Main executable
# --------------------------------------------------
add_executable(robot_control_main src/main.cpp)

ament_target_dependencies(robot_control_main rclcpp)

target_link_libraries(robot_control_main
  controller
  to_pose_server
)

rosidl_target_interfaces(robot_control_main
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# install(TARGETS
#   robot_control_main
#   DESTINATION lib/${PROJECT_NAME}
# )


# --------------------------------------------------
# Installation
# --------------------------------------------------
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS
    controller
    position_controller
    three_wheels_kinematics
    to_pose_server
    robot_control_main
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# --------------------------------------------------
# Export
# --------------------------------------------------
ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  utils
  studica_control
)

ament_package()
