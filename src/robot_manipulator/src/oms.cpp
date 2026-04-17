#include "robot_manipulator/oms.hpp"

Oms::Oms() : Node("manipulator_server") {

    this->declare_parameter<int>   ("manipulator.elevator",        0);
    this->declare_parameter<float> ("manipulator.low_height",      0);
    this->declare_parameter<float> ("manipulator.high_height",     0);
    this->declare_parameter<float> ("manipulator.tolerance",       0);
    this->declare_parameter<float> ("manipulator.pinionRadius",    0);
    this->declare_parameter<float> ("manipulator.max_speed",       0);
    this->declare_parameter<float> ("manipulator.gear_ratio",      0);
    this->declare_parameter<float> ("manipulator.max_motor_speed", 0);

    e_              = this->get_parameter("manipulator.elevator"        ).as_int();
    low_height      = this->get_parameter("manipulator.low_height"      ).as_double();
    high_height     = this->get_parameter("manipulator.high_height"     ).as_double();
    tolerance       = this->get_parameter("manipulator.tolerance"       ).as_double();
    pinionRadius    = this->get_parameter("manipulator.pinionRadius"    ).as_double();
    max_speed       = this->get_parameter("manipulator.max_speed"       ).as_double();
    gear_ratio      = this->get_parameter("manipulator.gear_ratio"      ).as_double();
    max_motor_speed = this->get_parameter("manipulator.max_motor_speed" ).as_double();

    height_pub_ = this->create_publisher<std_msgs::msg::Float32>( "/robot/manipulator/height", 10);

    action_server_ = rclcpp_action::create_server<OmsCommand>( this, "robot/oms/control",
        std::bind(&Oms::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&Oms::handle_cancel, this, std::placeholders::_1),
        std::bind(&Oms::handle_accepted, this, std::placeholders::_1)
    );

    enc_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>("motor/get_encoder", 10, 
        std::bind(&Oms::encCallback, this, std::placeholders::_1));

    limit_high_sub_ = this->create_subscription<std_msgs::msg::Bool>("/robot/sensor/limit_switch/high/raw", 10, 
        std::bind(&Oms::limit_high_Callback, this, std::placeholders::_1));
    limit_low_sub_  = this->create_subscription<std_msgs::msg::Bool>("/robot/sensor/limit_switch/low/raw", 10, 
        std::bind(&Oms::limit_low_Callback, this, std::placeholders::_1));
    stop_button_sub_  = this->create_subscription<std_msgs::msg::Bool>("/robot/button/stop/raw", 10, 
        std::bind(&Oms::stop_Callback, this, std::placeholders::_1));

    speed_client_ = this->create_client<robot_control::srv::SetSpeed>("motor/set_motor_speed");

    RCLCPP_INFO(this->get_logger(), "OMS action server ready");

    pid.initPid(0.6, 1.0, 0.0, 3.0, -3.0);
}

rclcpp_action::GoalResponse Oms::handle_goal( const rclcpp_action::GoalUUID &, std::shared_ptr<const OmsCommand::Goal> goal){
    if (goal->command > OmsCommand::Goal::RESET)
        return rclcpp_action::GoalResponse::REJECT;

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse Oms::handle_cancel(const std::shared_ptr<GoalHandleOms>){
    RCLCPP_WARN(this->get_logger(), "OMS goal canceled");
    return rclcpp_action::CancelResponse::ACCEPT;
}

void Oms::handle_accepted(const std::shared_ptr<GoalHandleOms> goal_handle){
    std::thread{std::bind(&Oms::execute, this, goal_handle)}.detach();
}

/* ---------------- EXECUTE ---------------- */

void Oms::execute(const std::shared_ptr<GoalHandleOms> goal_handle){
    
    auto result = std::make_shared<OmsCommand::Result>();

    if( goal_handle->get_goal()->command == OmsCommand::Goal::DRIVE ){
        oms_drive(goal_handle, result);
    }else if( goal_handle->get_goal()->command == OmsCommand::Goal::RESET ){
        oms_reset(goal_handle, result);
    }
}


void Oms::oms_drive( const std::shared_ptr<GoalHandleOms> goal_handle,
                           std::shared_ptr<OmsCommand::Result> result ){

    RCLCPP_INFO(this->get_logger(), "Oms Driver started");

    double desired_speed = 0;

    double current_time  = this->now().seconds();
    double previous_time = this->now().seconds();
    double elapsed_time = 0;

    int current_enc  = elevator_encoder;
    int previous_enc = elevator_encoder;

    double desired_height = goal_handle->get_goal()->value;

    if ( desired_height > high_height ){ desired_height = high_height; }
    if ( desired_height < low_height  ){ desired_height = low_height;  }
        
    RCLCPP_INFO(this->get_logger(), "Desired Height is %f", desired_height);

    auto speed = std::make_shared<robot_control::srv::SetSpeed::Request>();

    auto feedback = std::make_shared<OmsCommand::Feedback>();

    rclcpp::Rate rate(50);
    do{
        if (goal_handle->is_canceling()){
                speed->motor = e_;
                speed->speed = 0;
                speed_client_->async_send_request( speed );
                result->success = false;
                goal_handle->canceled(result);
                return;
            }

        int enc;
        bool high, low, stop;

        {
            std::lock_guard<std::mutex> lock(state_mutex);
            enc   = elevator_encoder;
            high  = limit_high_state;
            low   = limit_low_state;
            stop  = stop_state;
        }

        current_time = this->now().seconds();
        double delta_time = current_time - previous_time;                  // [s]
        previous_time = current_time;

        current_enc = enc;
        float delta_enc = current_enc - previous_enc;
        previous_enc = current_enc;

        //Pinion Velocity
        double elevatorVelocity  = ((2 * M_PI * pinionRadius * delta_enc) / ( (ticks_per_rotation_ * gear_ratio) * delta_time));   // [cm/s]

        if ( std::isnan(elevatorVelocity) || std::isinf(elevatorVelocity) ){ elevatorVelocity  = 0; }
        
        //Elevation Displacement
        float delta_elev  = elevatorVelocity  * delta_time; // Displacement per iteration

        height = height + delta_elev;   // [cm]

        if( !high ){ height = high_height; }
        if( !low  ){ height =  low_height; }

        double elev_diff  = desired_height - height;

        desired_speed = (elev_diff / 5.0) * max_speed;

        desired_speed = std::max( std::min( desired_speed, max_speed ), -1 * max_speed );
        if( std::abs(elev_diff) < tolerance ){ desired_speed = 0; }

        if ( !stop ){  // Stop the Motors when the Stop Button is pressed
            
            // hardware->StopActuators();

            feedback->state = "STOP";

            pid.reset();

            speed->motor = e_;
            speed->speed = 0;
            speed_client_->async_send_request( speed );

            elapsed_time = 0;
        }else{
            // hardware->ReactivateActuators();

            feedback->state = "DRIVING";

            double pid_speed = pid.computeCommand( (desired_speed - elevatorVelocity), (uint64_t )(delta_time * 1e9) );

            RCLCPP_INFO(this->get_logger(), "height %f d_s %f c_s %f pid_s %f", height, desired_speed, elevatorVelocity, pid_speed);

            speed->motor = e_;
            speed->speed = pid_speed / max_motor_speed;
            speed_client_->async_send_request( speed );
        }
        
        elapsed_time = elapsed_time + delta_time;

        feedback->current_height = height;
        goal_handle->publish_feedback(feedback);

        std_msgs::msg::Float32 h_msg;
        h_msg.data = height;

        height_pub_->publish( h_msg );

        if( elapsed_time > 10 ){ break; }

        rate.sleep();

    }while( desired_speed != 0 );

    speed->motor = e_;
    speed->speed = 0;
    speed_client_->async_send_request( speed );

    result->success = true;
    result->final_height = height;
    goal_handle->succeed(result);
}

void Oms::oms_reset( const std::shared_ptr<GoalHandleOms> goal_handle,
                           std::shared_ptr<OmsCommand::Result> result)
{
    RCLCPP_INFO(this->get_logger(), "Oms Reset started");

    auto speed = std::make_shared<robot_control::srv::SetSpeed::Request>();
    auto feedback = std::make_shared<OmsCommand::Feedback>();

    speed->motor = e_;

    double h = height;

    bool high, low, stop;

    int direction = goal_handle->get_goal()->value;

    rclcpp::Rate rate(10);
    do{
        if (goal_handle->is_canceling())
            {
                speed->speed = 0;
                speed_client_->async_send_request( speed );
                result->success = false;
                goal_handle->canceled(result);
                return;
            }
        {
            std::lock_guard<std::mutex> lock(state_mutex);
            high  = limit_high_state;
            low   = limit_low_state;
            stop  = stop_state;
        }

        if( !stop ){
            speed->speed = 0;
            h = height;
        }else if( direction == 1 ){
            speed->speed = 0.4;
            h = high_height;
        }else if( direction == -1 ){
            speed->speed = -0.2;
            h = low_height;
        }

        speed_client_->async_send_request( speed );

        feedback->state = "RESETTING";
        feedback->current_height = height;
        goal_handle->publish_feedback(feedback);

        rate.sleep();
    }while( (direction == 1 && high) || (direction == -1 && low) );

    height = h;

    result->success = true;
    result->final_height = height;
    goal_handle->succeed(result);

    RCLCPP_INFO(this->get_logger(), "New Height is %f", height);
}