#include "robot_core/utils/core.hpp"

template<typename ActionT>
typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult Core::wait_for_action( typename rclcpp_action::Client<ActionT>::SharedPtr & client, typename ActionT::Goal goal ){

    if (!client->wait_for_action_server()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for action server");
        return {};
    }

    auto goal_handle_future = client->async_send_goal(goal);

    // Wait for goal to be accepted
    if (rclcpp::spin_until_future_complete(this->shared_from_this(), goal_handle_future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Failed to send goal");
        return {};
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(this->shared_from_this()->get_logger(), "Goal was rejected by server");
        return {};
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
            return result_future.get();
        }
        if (ret == rclcpp::FutureReturnCode::INTERRUPTED) {
            return {};
        }
    }

    return {};

}

bool Core::move_arm_to_pose(double x, double y, double z,
                            double roll, double pitch, double yaw) {
    MoveToPose::Goal goal;
    goal.x = x;
    goal.y = y;
    goal.z = z;
    goal.roll = roll;
    goal.pitch = pitch;
    goal.yaw = yaw;

    const auto result = wait_for_action<MoveToPose>(arm_pose_c_, goal);
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        !result.result || !result.result->success) {
        RCLCPP_ERROR(this->get_logger(), "Arm movement failed: %s",
                     result.result ? result.result->message.c_str() : "No action result received");
        return false;
    }

    RCLCPP_INFO(this->get_logger(), "Arm movement completed: %s", result.result->message.c_str());
    return true;
}

void Core::set_position( double x, double y, double th ){

    auto request = std::make_shared<utils::srv::Pose::Request>();
    request->x = x;
    request->y = y;
    request->theta = th * ( M_PI / 180.0 );

    auto future = set_position_c_->async_send_request(request);

    // Wait for the result
    if (rclcpp::spin_until_future_complete(this->shared_from_this(), future) == rclcpp::FutureReturnCode::SUCCESS)
         { RCLCPP_INFO (this->get_logger(), "New pose set to %f, %f and %f", x, y, th); }
    else { RCLCPP_ERROR(this->get_logger(), "Failed to call service set_position"); }

    delay(500);
}

void Core::position_driver( double x, double y, double th ){

    RCLCPP_INFO(this->get_logger(), "New target set to %f, %f and %f", x, y, th);

    ToPose::Goal goal;
    goal.x = x;
    goal.y = y;
    goal.theta = th;

    wait_for_action<ToPose>( to_pose_c_, goal );

}

void Core::navigate_to_pose( double x, double y, double th ){

    NavigateToPose::Goal goal_msg;

    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();

    goal_msg.pose.pose.position.x = x;
    goal_msg.pose.pose.position.y = y;
    goal_msg.pose.pose.position.z = 0.0;

    goal_msg.pose.pose.orientation.z = sin((th * ( M_PI / 180.0 ) ) / 2.0);
    goal_msg.pose.pose.orientation.w = cos((th * ( M_PI / 180.0 ) ) / 2.0);

    wait_for_action<NavigateToPose>( nav2_goal_c_, goal_msg );
}

void Core::oms_driver( double height ){

    RCLCPP_INFO(this->get_logger(), "New OMS Height set to %f", height);

    if( use_sim_time ){
        auto msg = trajectory_msgs::msg::JointTrajectory();

        msg.joint_names = {
            "tower_joint",
            "elev_joint",
            "arm_joint"
        };

        trajectory_msgs::msg::JointTrajectoryPoint point;

        point.positions = {
          tower_joint_,   
          height,  
          arm_joint_
        };

        elev_joint_ = height;

        point.time_from_start = rclcpp::Duration::from_seconds(2.0);

        msg.points.push_back(point);
    
        joints_pub_->publish(msg);      

    }else{
        OmsCommand::Goal goal;
        goal.command = goal.DRIVE;
        goal.value = height * 100;
    
        wait_for_action<OmsCommand>( oms_driver_c_, goal );
    }
}

void Core::oms_reset( double direction ){

    RCLCPP_INFO(this->get_logger(), "OMS Reset %f", direction);

    if( use_sim_time ){
        
    }else{
        OmsCommand::Goal goal;
        goal.command = goal.RESET;
        goal.value = direction;
    
        wait_for_action<OmsCommand>( oms_driver_c_, goal );
    }
}

void Core::set_servo( std::string servo, double angle ){


    RCLCPP_INFO(this->get_logger(), "Set servo %c to %f", servo, angle);

    if( use_sim_time ){
        auto msg = trajectory_msgs::msg::JointTrajectory();

        msg.joint_names = {
            "tower_joint",
            "elev_joint",
            "arm_joint"
        };

        trajectory_msgs::msg::JointTrajectoryPoint point;

        if      ( servo == "base" ){
            double tower = (( Utils::close_angle(angle) / 180.0 ) * M_PI );
            point.positions = { tower, elev_joint_, arm_joint_ };
            tower_joint_ = tower;
        }else if( servo == "arm" ){
            double arm = angle * ( 0.1 / M_PI ) + 0.1;
            point.positions = { tower_joint_, elev_joint_, arm };
            arm_joint_ = arm;
        }

        point.time_from_start = rclcpp::Duration::from_seconds(2.0);

        msg.points.push_back(point);
    
        joints_pub_->publish(msg);    
    }else{
        auto request = std::make_shared<robot_manipulator::srv::SetServo::Request>();
        request->servo = servo;
        request->angle = angle;
    
        auto future = set_servo_c_->async_send_request(request);
    
        // Wait for the result
        if (rclcpp::spin_until_future_complete(this->shared_from_this(), future) == rclcpp::FutureReturnCode::SUCCESS)
             { RCLCPP_INFO (this->get_logger(), "Servo %s set to %f", servo.c_str(), angle); }
        else { RCLCPP_ERROR(this->get_logger(), "Failed to call service set_servo"); }
    }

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

    RCLCPP_INFO(this->get_logger(), "Get sensor %s: %f", sensor.c_str(), wrapped_result.result->value);

    return wrapped_result.result->value;
}

double Core::SB() { return get_sensor( "laser_back"  ) + sensor_offset_back; }
double Core::SBL(){ return get_sensor( "laser_left"  ) + sensor_offset_back_left; }
double Core::SBR(){ return get_sensor( "laser_right" ) + sensor_offset_back_right; }
double Core::SL() { return get_sensor( "laser_left"  ) + sensor_offset_left;  }
double Core::SR() { return get_sensor( "laser_right" ) + sensor_offset_right; }
double Core::SF() { return get_sensor( "laser_back"  ) + sensor_offset_front; }


void Core::JointCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::unordered_map<std::string, float_t> map;

    for (size_t i = 0; i < msg->name.size(); ++i){
        map[msg->name[i]] = msg->position[i];
    }

    tower_joint_ = map["tower_joint"];
    elev_joint_  = map["elev_joint"];
    arm_joint_   = map["arm_joint"];

    // RCLCPP_INFO(this->get_logger(), "tower_joint_ %f elev_joint_ %f, arm_joint_ %f", tower_joint_, elev_joint_, arm_joint_ );

}
