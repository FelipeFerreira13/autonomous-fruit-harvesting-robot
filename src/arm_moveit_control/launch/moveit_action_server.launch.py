from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder("firefighter", package_name="arm_moveit_control")
        .robot_description(file_path="config/firefighter.urdf.xacro")
        .robot_description_semantic(file_path="config/firefighter.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    moveit_action_server = Node(
        package="arm_moveit_control",
        executable="moveit_action_server",
        name="moveit_action_server",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": False
            }
        ]
    )

    return LaunchDescription([
        moveit_action_server
    ])