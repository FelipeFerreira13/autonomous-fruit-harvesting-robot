from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_share = get_package_share_directory('robot_core')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')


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

    node = [ control, manipulator, localization ]
    return LaunchDescription( node )