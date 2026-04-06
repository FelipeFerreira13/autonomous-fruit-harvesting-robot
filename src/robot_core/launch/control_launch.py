from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():

    pkg_share = get_package_share_directory('robot_core')
    description_pkg = get_package_share_directory('robot_description')

    control = Node(
        package='robot_control',
        executable='main',
        name='robot_control',
        output='screen'
    )

    manipulator = Node(
        package='robot_manipulator',
        executable='main',
        name='robot_manipulator',
        output='screen'
    )

    localization = Node(
        package='robot_localization',
        executable='main',
        name='robot_localization',
        output='screen'
    )

    core = Node(
        package='robot_core',
        executable='main',
        name='robot_core',
        output='screen'
    )

    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_pkg, 'launch', 'robot_description.launch.py')
        )
    )

    node = [ control, manipulator, localization, robot_description_launch ]
    return LaunchDescription( node )