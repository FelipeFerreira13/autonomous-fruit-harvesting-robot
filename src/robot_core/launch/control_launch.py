from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
import yaml

def generate_launch_description():

    pkg_share = get_package_share_directory('robot_core')
    description_pkg = get_package_share_directory('robot_description')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    control = Node(
        package='robot_control',
        executable='main',
        # name='controller_server',
        output='screen',
        parameters=[params_file]
    )

    manipulator = Node(
        package='robot_manipulator',
        executable='main',
        # name='robot_manipulator',
        output='screen',
        parameters=[params_file]
    )

    localization = Node(
        package='robot_localization',
        executable='main',
        # name='robot_localization',
        output='screen',
        parameters=[params_file]
    )

    joints = Node(
        package='robot_joints',
        executable='main',
        # name='robot_localization',
        output='screen',
        parameters=[params_file]
    )

    core = Node(
        package='robot_core',
        executable='main',
        name='robot_core',
        output='screen',
        parameters=[params_file]
    )

    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_pkg, 'launch', 'robot_description.launch.py')
        )
    )

    node = [ 
        control, 
        manipulator, 
        localization, 
        # joints,
        robot_description_launch
    ]

    return LaunchDescription( node )