cmake_minimum_required(VERSION 3.8)
project(robot_manipulator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_typesupport_c REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(utils REQUIRED)
find_package(robot_control REQUIRED)
find_package(control_toolbox REQUIRED)



# --------------------------------------------------
# Action generation
# --------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/OmsCommand.action"
  "srv/SetServo.srv"
  "msg/GetServo.msg"
  DEPENDENCIES
)

rosidl_get_typesupport_target(typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")


# --------------------------------------------------
# Oms library
# --------------------------------------------------
add_library(oms src/oms.cpp)

target_include_directories(oms
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(oms 
  rclcpp
  rclcpp_action
  geometry_msgs
  utils
  robot_control
  control_toolbox
)

target_link_libraries( oms "${typesupport_target}" )

# --------------------------------------------------
# Servo library
# --------------------------------------------------
add_library(servo src/servo.cpp)

target_include_directories(servo
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(servo 
  rclcpp
  geometry_msgs
  utils
  robot_control
)

target_link_libraries( servo "${typesupport_target}" )

# --------------------------------------------------
# Main executable
# --------------------------------------------------
add_executable(main src/main.cpp)

ament_target_dependencies(main 
  rclcpp
)

target_link_libraries(main
  servo
  oms
)


install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  oms
  servo
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install the executable separately
install(
  TARGETS main
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  rclcpp_action
  std_srvs
  utils
  robot_control
  control_toolbox
)

ament_package()
