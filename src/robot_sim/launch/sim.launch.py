from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_path = get_package_share_directory('robot_sim')
    description_pkg = get_package_share_directory('robot_description')

    world = os.path.join(pkg_path, 'world', 'world.world')
    # world = os.path.join(pkg_path, 'world', 'empty.world')

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock'
        ),

        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                world,
                '-s', 'libgazebo_ros_init.so',      # initializes Gazebo’s ROS interface, especially simulated time and ROS node integration
                '-s', 'libgazebo_ros_factory.so'    # lets ROS spawn models into Gazebo
            ],
            output='screen'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    description_pkg,
                    'launch',
                    'robot_description.launch.py'
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time
            }.items()
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'my_robot'
            ],
            output='screen'
        ),


        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'use_sim_time': use_sim_time
            }],
            output='screen'
        ),

        # Node(
        #     package='robot_joints',
        #     executable='main',
        #     name='robot_joints',
        #     parameters=[{
        #         'use_sim_time': use_sim_time
        #     }],
        #     output='screen'
        # ),

    ])