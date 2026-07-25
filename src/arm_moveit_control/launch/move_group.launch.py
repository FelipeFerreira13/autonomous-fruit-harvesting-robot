from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


# set use_sim_time
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("firefighter", package_name="arm_moveit_control")
        .robot_description(file_path="config/firefighter.urdf.xacro")
        .robot_description_semantic(file_path="config/firefighter.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(
            pipelines=["ompl"],
            default_planning_pipeline="ompl"
        )
        .to_moveit_configs()
    )

    ld = generate_move_group_launch(moveit_config) 
    ld.entities.insert(0, DeclareLaunchArgument(
        "use_sim_time", default_value="true"
    ))
    ld.entities.insert(1, SetParameter(
        name="use_sim_time",
        value=ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        ),
    ))
    return ld