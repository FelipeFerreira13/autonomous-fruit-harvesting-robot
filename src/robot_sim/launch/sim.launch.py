from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_path = get_package_share_directory('robot_sim')

    world = os.path.join(pkg_path, 'world', 'simple_world.world')
    # world = os.path.join(pkg_path, 'world', 'empty.world')

    xacro = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')

    return LaunchDescription([

        ExecuteProcess( 
            cmd=['gazebo', '--verbose', world, '-s', 'libgazebo_ros_factory.so'], 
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

# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import IncludeLaunchDescription, TimerAction
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# from launch.substitutions import Command
# from ament_index_python.packages import get_package_share_directory
# import os

# def generate_launch_description():

#     pkg_path = get_package_share_directory('robot_sim')
#     gazebo_pkg = get_package_share_directory('gazebo_ros')

#     xacro_file = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')

#     return LaunchDescription([

#         # Launch Gazebo
#         IncludeLaunchDescription(
#             PythonLaunchDescriptionSource(
#                 os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
#             ),
#             launch_arguments={'world': 'empty.world'}.items()
#         ),

#         # Spawn AFTER xacro is processed
#         TimerAction(
#             period=2.0,
#             actions=[
#                 Node(
#                     package='gazebo_ros',
#                     executable='spawn_entity.py',
#                     arguments=[
#                         '-topic', 'robot_description',
#                         '-entity', 'my_robot'
#                     ],
#                     output='screen'
#                 )
#             ]
#         ),

#         # Publish robot_description (Xacro processed here)
#         Node(
#             package='robot_state_publisher',
#             executable='robot_state_publisher',
#             parameters=[{
#                 'robot_description': Command(['xacro ', xacro_file])
#             }]
#         ),
#     ])