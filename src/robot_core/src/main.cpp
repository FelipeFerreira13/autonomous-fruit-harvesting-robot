#include "robot_core/utils/core.hpp"

Core::Core(const std::string execute) : Node("core_node"), execute_(execute) {
    
    to_pose_c_    = rclcpp_action::create_client<ToPose>    (this, "/to_pose"          );
    oms_driver_c_ = rclcpp_action::create_client<OmsCommand>(this, "/robot/oms/control");

}

void Core::run(){

    if( execute_ == "main_task" ){
        main_task();
    }
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);
    rclcpp::init(argc, argv);

    rclcpp::executors::MultiThreadedExecutor executor;

    auto core = std::make_shared<Core>( "main_task" );

    core->run();

    rclcpp::shutdown();
    return 0;
}
