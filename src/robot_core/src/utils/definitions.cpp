#include "robot_core/utils/core.hpp"

template<typename ActionT>
void Core::wait_for_action( typename rclcpp_action::Client<ActionT>::SharedPtr & client, typename ActionT::Goal goal ){

    client->wait_for_action_server();

    auto goal_handle_future = client->async_send_goal(goal);

    // Wait for goal to be accepted
    if (rclcpp::spin_until_future_complete(this->shared_from_this(), goal_handle_future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Failed to send goal");
        return;
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Goal was rejected by server");
        return;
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

}

void Core::position_driver( double x, double y, double th ){

    RCLCPP_INFO(this->get_logger(), "New target set to %f, %f and %f", x, y, th);

    ToPose::Goal goal;
    goal.x = x / 100.0;
    goal.y = y / 100.0;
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