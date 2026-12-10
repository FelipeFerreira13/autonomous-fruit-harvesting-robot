from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def generate_launch_description():

    pkg_path = get_package_share_directory('robot_description')
    moveit_path = get_package_share_directory('arm_moveit_control')


    config_file = os.path.join(get_package_share_directory('robot_core'), 'config', 'params.yaml')

    with open(config_file, 'r') as f:
        config = yaml.safe_load(f)
    
    three_wheel_enable = config['controller_server']['ros__parameters']['omni_drive']['enabled']

    if(three_wheel_enable): 
        xacro = os.path.join(pkg_path, 'urdf', 'three_wheels', 'robot.urdf.xacro')
    else:                   
        # xacro = os.path.join(pkg_path, 'urdf', 'four_wheels', 'robot.urdf.xacro')
        xacro = os.path.join(pkg_path, 'urdf', 'diff_terrain', 'robot.urdf.xacro')


    # xacro = os.path.join(moveit_path, 'config','firefighter.urdf.xacro')


    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': Command(['xacro ', xacro])
            }]
        ),

    ])
