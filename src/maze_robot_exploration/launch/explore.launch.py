import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('maze_robot_exploration')
    params = os.path.join(pkg, 'config', 'exploration.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='maze_robot_exploration',
            executable='frontier_explorer_node',
            name='frontier_explorer_node',
            parameters=[params, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])