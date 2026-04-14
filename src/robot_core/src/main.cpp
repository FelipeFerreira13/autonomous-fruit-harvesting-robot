#include "robot_core/utils/core.hpp"

Core::Core(const std::string execute) : Node("core_node"), execute_(execute) {

    // start_sub_ = this->create_subscription<std_msgs::msg::Bool>("robot/button/start/raw", 10, 
    //     std::bind(&Core::StartButtonCallback, this, std::placeholders::_1));
    
    to_pose_c_    = rclcpp_action::create_client<ToPose>    (this, "/to_pose"          );
    oms_driver_c_ = rclcpp_action::create_client<OmsCommand>(this, "/robot/oms/control");
    sensor_c_     = rclcpp_action::create_client<SensorCommand>(this, "/robot/sensor/control");
    nav2_goal_c_  = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");

    linear_align_c_ = this->create_client<robot_localization::srv::SensorDriver>("robot/sensor/sensor_driver");
    get_sensor_c_   = this->create_client<robot_localization::srv::GetData>("robot/sensor/filtered/distance");
    set_position_c_ = this->create_client<utils::srv::Pose>("robot/position/set_pose");
    set_servo_c_    = this->create_client<robot_manipulator::srv::SetServo>("robot/servo/set");

}

void Core::run(){

    if( execute_ == "main_task" ){
        main_task();
    }
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    auto core = std::make_shared<Core>( "main_task" );

    // core->executor.add_node( core );

    core->run();

    rclcpp::shutdown();
    return 0;
}
