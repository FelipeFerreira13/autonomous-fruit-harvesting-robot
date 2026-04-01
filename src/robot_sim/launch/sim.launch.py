from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_path = get_package_share_directory('robot_sim')

    world = os.path.join(pkg_path, 'world', 'world.world')
    # world = os.path.join(pkg_path, 'world', 'empty.world')

    xacro = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')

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
        
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': Command(['xacro ', xacro])
            }]
        ),

    ])
