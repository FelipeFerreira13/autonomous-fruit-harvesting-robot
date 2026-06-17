from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_spawn_controllers_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("firefighter", package_name="arm_moveit_control")
        .robot_description(file_path="config/firefighter.urdf.xacro")
        .robot_description_semantic(file_path="config/firefighter.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return generate_spawn_controllers_launch(moveit_config)
