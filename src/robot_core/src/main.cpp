#include "robot_core/utils/core.hpp"

Core::Core(const std::string execute) : Node("core_node"), execute_(execute) {

    this->declare_parameter<float> ("sensor.sensor_offset_back", 0);
    this->declare_parameter<float> ("sensor.sensor_offset_back_right", 0);
    this->declare_parameter<float> ("sensor.sensor_offset_back_left", 0);
    this->declare_parameter<float> ("sensor.sensor_offset_front", 0);
    this->declare_parameter<float> ("sensor.sensor_offset_left", 0);
    this->declare_parameter<float> ("sensor.sensor_offset_right", 0);

    sensor_offset_back = this->get_parameter("sensor.sensor_offset_back" ).as_double();
    sensor_offset_back_right = this->get_parameter("sensor.sensor_offset_back_right" ).as_double();
    sensor_offset_back_left = this->get_parameter("sensor.sensor_offset_back_left" ).as_double();
    sensor_offset_front = this->get_parameter("sensor.sensor_offset_front" ).as_double();
    sensor_offset_left = this->get_parameter("sensor.sensor_offset_left" ).as_double();
    sensor_offset_right = this->get_parameter("sensor.sensor_offset_right" ).as_double();

    use_sim_time = this->get_parameter("use_sim_time" ).as_bool();

    RCLCPP_INFO (this->get_logger(), "use_sim_time: %i", use_sim_time);

    // start_sub_ = this->create_subscription<std_msgs::msg::Bool>("robot/button/start/raw", 10, 
    //     std::bind(&Core::StartButtonCallback, this, std::placeholders::_1));

    joints_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10, 
        std::bind(&Core::JointCallback, this, std::placeholders::_1));
    
    joints_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>( "/manipulator_controller/joint_trajectory", 10 );
    
    
    to_pose_c_    = rclcpp_action::create_client<ToPose>        (this, "/to_pose"          );
    oms_driver_c_ = rclcpp_action::create_client<OmsCommand>    (this, "/robot/oms/control");
    sensor_c_     = rclcpp_action::create_client<SensorCommand> (this, "/robot/sensor/control");
    nav2_goal_c_  = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");
    arm_pose_c_   = rclcpp_action::create_client<MoveToPose>(this, "/move_to_pose");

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
