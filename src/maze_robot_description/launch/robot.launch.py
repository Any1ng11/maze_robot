import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('maze_robot_description')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time')
    spawn_x      = LaunchConfiguration('spawn_x')
    spawn_y      = LaunchConfiguration('spawn_y')
    spawn_yaw    = LaunchConfiguration('spawn_yaw')
    robot_name   = LaunchConfiguration('robot_name')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true']), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('spawn_x',    default_value='0.0'),
        DeclareLaunchArgument('spawn_y',    default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw',  default_value='0.0'),
        DeclareLaunchArgument('robot_name', default_value='maze_robot'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': use_sim_time}],
             output='screen'),

        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', '/robot_description',
                        '-name', robot_name,
                        '-x', spawn_x, '-y', spawn_y, '-z', '0.05',
                        '-Y', spawn_yaw],
             output='screen'),
    ])