#include "robot_core/utils/core.hpp"

template<typename ActionT>
typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult Core::wait_for_action( typename rclcpp_action::Client<ActionT>::SharedPtr & client, typename ActionT::Goal goal ){

    client->wait_for_action_server();

    auto goal_handle_future = client->async_send_goal(goal);

    // Wait for goal to be accepted
    if (rclcpp::spin_until_future_complete(this->shared_from_this(), goal_handle_future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Failed to send goal");
        // return;
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Goal was rejected by server");
        // return;
    }

    // Request the result
    auto result_future = client->async_get_result(goal_handle);

    // Loop while waiting for the result, printing feedback
    while (rclcpp::ok()) {
        // Spin a bit so callbacks are processed
        auto ret = rclcpp::spin_until_future_complete(
            this->shared_from_this(),
            result_future,
            std::chrono::milliseconds(100)   // spin for 100ms at a time
        );

        if (ret == rclcpp::FutureReturnCode::SUCCESS) {
            break;
        }
    }

    return result_future.get();

}

void Core::set_position( double x, double y, double th ){
    RCLCPP_INFO(this->get_logger(), "New pose set to %f, %f and %f", x, y, th);

    auto srv = std::make_shared<utils::srv::Pose::Request>();
    srv->x = x;
    srv->y = y;
    srv->theta = th;

    set_position_c_->async_send_request( srv );
}

void Core::position_driver( double x, double y, double th ){

    RCLCPP_INFO(this->get_logger(), "New target set to %f, %f and %f", x, y, th);

    ToPose::Goal goal;
    goal.x = x;
    goal.y = y;
    goal.theta = th;

    wait_for_action<ToPose>( to_pose_c_, goal );

}

void Core::oms_driver( double height ){

    RCLCPP_INFO(this->get_logger(), "New OMS Height set to %f", height);

    OmsCommand::Goal goal;
    goal.command = goal.DRIVE;
    goal.value = height;

    wait_for_action<OmsCommand>( oms_driver_c_, goal );

}

void Core::oms_reset( double direction ){

    RCLCPP_INFO(this->get_logger(), "OMS Reset %f", direction);

    OmsCommand::Goal goal;
    goal.command = goal.RESET;
    goal.value = direction;

    wait_for_action<OmsCommand>( oms_driver_c_, goal );
}

void Core::linear_align( double dist, std::string direction ){

    SensorCommand::Goal goal;
    goal.command = goal.LINEAR_ALIGN;
    goal.sensor = direction;
    goal.value = dist;

    auto wrapped_result = wait_for_action<SensorCommand>( sensor_c_, goal );
    
}

void Core::start_button(){
    RCLCPP_INFO(this->get_logger(), "Wait for Start Button");

    // rclcpp::Rate rate(10);
    // while ( start_button_state ){ 
    //     executor.spin_once( std::chrono::milliseconds(100) );
    //     rate.sleep(); 
    // }

    std::unique_lock<std::mutex> lock(start_mutex_);

    start_button_state = false;

    start_cv_.wait(lock, [this]() { return start_button_state; });

}

double Core::get_sensor( std::string sensor ){

    SensorCommand::Goal goal;
    goal.command = goal.GET_SENSOR;
    goal.sensor = sensor;

    auto wrapped_result = wait_for_action<SensorCommand>( sensor_c_, goal );

    RCLCPP_INFO(this->get_logger(), "Get sensor %s: %f", sensor, wrapped_result.result->value);

    return wrapped_result.result->value;
}

