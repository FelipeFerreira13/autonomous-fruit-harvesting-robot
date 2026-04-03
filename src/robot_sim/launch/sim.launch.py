from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():

    pkg_path = get_package_share_directory('robot_sim')

    world = os.path.join(pkg_path, 'world', 'world.world')
    # world = os.path.join(pkg_path, 'world', 'empty.world')

    description_pkg = get_package_share_directory('robot_description')

    return LaunchDescription([


        ExecuteProcess( 
            cmd=['gazebo', '--verbose', 
            world, 
            '-s', 'libgazebo_ros_init.so',      # initializes Gazebo’s ROS interface, especially simulated time and ROS node integration
            '-s', 'libgazebo_ros_factory.so'    # lets ROS spawn models into Gazebo
            ], 
            output='screen' 
        ), 
            
        Node( package='gazebo_ros', 
             executable='spawn_entity.py', 
             arguments=['-topic', 'robot_description', 
                        '-entity', 'my_robot'], 
             output='screen' 
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description_pkg, 'launch', 'robot_description.launch.py')
            )
        )
    

    ])
