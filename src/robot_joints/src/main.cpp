#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float32.hpp"

#include "robot_manipulator/msg/get_servo.hpp"

class JointStateManager : public rclcpp::Node
{
public:
    JointStateManager() : Node("joint_state_manager")
    {

        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>( "/joint_states", 10);


        servo_sub_ = this->create_subscription<robot_manipulator::msg::GetServo>( "/robot/servo/state", 10,
            std::bind(&JointStateManager::servoCallback, this, std::placeholders::_1));

        height_sub_ = this->create_subscription<std_msgs::msg::Float32>( "/robot/manipulator/height", 10,
            std::bind(&JointStateManager::heightCallback, this, std::placeholders::_1));

        left_wheel_sub_ = this->create_subscription<std_msgs::msg::Float64>( "/left_wheel_angle", 10,
            std::bind(&JointStateManager::leftWheelCallback, this, std::placeholders::_1));

        right_wheel_sub_ = this->create_subscription<std_msgs::msg::Float64>( "/right_wheel_angle", 10,
            std::bind(&JointStateManager::rightWheelCallback, this, std::placeholders::_1));


        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),  // 20 Hz
            std::bind(&JointStateManager::publishJointStates, this));


        RCLCPP_INFO(this->get_logger(), "Joint State Manager started");
    }

private:
    void servoCallback(const robot_manipulator::msg::GetServo::SharedPtr msg)
    {
        std::unordered_map<std::string, float_t> servo_map;

        for (size_t i = 0; i < msg->servo.size(); ++i){
            servo_map[msg->servo[i]] = msg->angle[i];
        }

        tower_joint_ = servo_map["base"];
        arm_joint_ = servo_map["arm"] * ( 0.1 / M_PI ) + 0.1;     /* Rad to m */
        // elev_joint_ = servo_map["elevator"];

        // RCLCPP_INFO(this->get_logger(), "tower: %f, arm: %f", tower_joint_, arm_joint_);
    }

    void heightCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        elev_joint_ = msg->data;
    }

    void leftWheelCallback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        front_left_wheel_joint_ = msg->data;
    }

    void rightWheelCallback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        front_right_wheel_joint_ = msg->data;
    }

    void publishJointStates()
    {
        sensor_msgs::msg::JointState msg;

        msg.header.stamp = this->get_clock()->now();

        msg.name = {
            "front_left_wheel_joint",
            "front_right_wheel_joint",
            "rear_left_wheel_joint",
            "rear_right_wheel_joint",
            "left_wheel_joint", 
            "right_wheel_joint",
            "back_wheel_joint", 
            "tower_joint",
            "elev_joint",
            "arm_joint"
        };

        msg.position = {
            front_left_wheel_joint_,
            front_right_wheel_joint_,
            rear_left_wheel_joint_,
            rear_right_wheel_joint_,
            left_wheel_, 
            right_wheel_,
            back_wheel_, 
            tower_joint_,
            elev_joint_,
            arm_joint_
        };

        joint_pub_->publish(msg);
    }

    double front_left_wheel_joint_ = 0.0;
    double front_right_wheel_joint_ = 0.0;
    double rear_left_wheel_joint_ = 0.0;
    double rear_right_wheel_joint_ = 0.0;
    double left_wheel_  = 0.0;
    double right_wheel_ = 0.0;
    double back_wheel_  = 0.0;
    double tower_joint_ = 0.0;
    double elev_joint_ = 0.35;
    double arm_joint_ = 0.0;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;

    rclcpp::Subscription<robot_manipulator::msg::GetServo>::SharedPtr servo_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr height_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr left_wheel_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr right_wheel_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JointStateManager>());
    rclcpp::shutdown();
    return 0;
}