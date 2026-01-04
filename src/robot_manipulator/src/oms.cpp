#include "robot_manipulator/oms.hpp"

Oms::Oms() : Node("oms_node") {

    oms_driver_srv_ = this->create_service<utils::srv::Float32>( "robot/oms/oms_driver", 
        std::bind(&Oms::oms_driver_server, this, std::placeholders::_1, std::placeholders::_2));
    reset_srv_      = this->create_service<utils::srv::Float32>( "robot/oms/reset", 
        std::bind(&Oms::reset_server, this, std::placeholders::_1, std::placeholders::_2));

    enc_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>("motor/get_encoder", 10, 
        std::bind(&Oms::encCallback, this, std::placeholders::_1));

    limit_high_sub_ = this->create_subscription<std_msgs::msg::Bool>("/robot/sensor/limit_switch/high", 10, 
        std::bind(&Oms::limit_high_Callback, this, std::placeholders::_1));
    limit_low_sub_  = this->create_subscription<std_msgs::msg::Bool>("/robot/sensor/limit_switch/low", 10, 
        std::bind(&Oms::limit_low_Callback, this, std::placeholders::_1));
    stop_button_sub_  = this->create_subscription<std_msgs::msg::Bool>("/robot/button/stop", 10, 
        std::bind(&Oms::stop_Callback, this, std::placeholders::_1));

    speed_client_ = this->create_client<robot_control::srv::SetSpeed>("motor/set_motor_speed");
}

void Oms::oms_driver_server( std::shared_ptr<utils::srv::Float32::Request> request, std::shared_ptr<utils::srv::Float32::Response> response ){
  
  /*
  *  Creating a new thread allows the node executer to run freely without 
  *  blocking subscribers and publishers while the service runs.
  */
  
  std::thread driver{
    std::bind(&Oms::oms_driver, this, std::placeholders::_1),
    request->data
  };

  driver.join();

  response->status = true;
}

void Oms::oms_driver( double desired_height ){

    RCLCPP_INFO(this->get_logger(), "Oms Driver started");

    double desired_speed = 0;

    double current_time  = this->now().seconds();
    double previous_time = this->now().seconds();
    double elapsed_time = 0;

    int current_enc  = elevator_encoder;
    int previous_enc = elevator_encoder;

    if ( desired_height > high_height ){ desired_height = high_height; }
    if ( desired_height < low_height  ){ desired_height = low_height;  }
        
    RCLCPP_INFO(this->get_logger(), "Desired Height is %f", desired_height);

    auto speed = std::make_shared<robot_control::srv::SetSpeed::Request>();

    rclcpp::Rate rate(10);
    do{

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

            speed->motor = e_;
            speed->speed = 0;
            speed_client_->async_send_request( speed );

            elapsed_time = 0;
        }else{

            // hardware->ReactivateActuators();

            speed->motor = e_;
            speed->speed = desired_speed / max_motor_speed_;
            speed_client_->async_send_request( speed );
        }
        
        elapsed_time = elapsed_time + delta_time;

        if( elapsed_time > 20 ){ break; }

        rate.sleep();

    }while( desired_speed != 0 );

}

void Oms::reset_server( std::shared_ptr<utils::srv::Float32::Request> request, std::shared_ptr<utils::srv::Float32::Response> response ){
  
  std::thread reset{
    std::bind(&Oms::reset, this, std::placeholders::_1),
    request->data
  };

  reset.join();

  response->status = true;
}

void Oms::reset( float direction ){

    RCLCPP_INFO(this->get_logger(), "Oms Reset started");

    auto speed = std::make_shared<robot_control::srv::SetSpeed::Request>();
    speed->motor = e_;

    double h = height;

    bool high, low, stop;

    rclcpp::Rate rate(10);
    do{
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

        rate.sleep();
    }while( (direction == 1 && high) || (direction == -1 && low) );

    height = h;

    RCLCPP_INFO(this->get_logger(), "New Height is %f", height);
}