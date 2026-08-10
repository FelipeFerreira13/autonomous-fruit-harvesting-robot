cmake_minimum_required(VERSION 3.8)
project(robot_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(utils REQUIRED)
find_package(robot_control REQUIRED)
find_package(arm_moveit_control REQUIRED)
find_package(robot_manipulator REQUIRED)
find_package(robot_localization REQUIRED)



# --------------------------------------------------
# Definitions library
# --------------------------------------------------
add_library(definition src/utils/definitions.cpp)

target_include_directories(definition
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(definition 
  rclcpp
  std_msgs
  nav2_msgs
  utils
  robot_control
  arm_moveit_control
  robot_manipulator
  robot_localization
)

# --------------------------------------------------
# Procedures library
# --------------------------------------------------
add_library(procedures src/utils/procedures.cpp)

target_include_directories(procedures
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(procedures 
  rclcpp
  std_msgs
  nav2_msgs
  utils
  robot_control
  arm_moveit_control
  robot_manipulator
  robot_localization
)

# --------------------------------------------------
# Main Task library
# --------------------------------------------------
add_library(main_task src/tasks/main_task.cpp)

target_include_directories(main_task
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(main_task 
  rclcpp
  std_msgs
  nav2_msgs
  utils
  robot_control
  arm_moveit_control
  robot_manipulator
  robot_localization
)

target_link_libraries(main_task
  definition
  procedures
)

# --------------------------------------------------
# Main executable
# --------------------------------------------------
add_executable(main src/main.cpp)

ament_target_dependencies(main 
  rclcpp
  arm_moveit_control
)

target_link_libraries(main
  definition
  procedures
  main_task
)



install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  definition
  procedures
  main_task
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install the executable separately
install(
  TARGETS main
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch maps rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  nav2_msgs
  utils
  robot_control
  arm_moveit_control
  robot_manipulator
  robot_localization
)

ament_package()
