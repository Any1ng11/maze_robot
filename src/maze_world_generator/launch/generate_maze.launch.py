import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('maze_world_generator')
    params = os.path.join(pkg, 'config', 'maze_params.yaml')
    return LaunchDescription([
        Node(
            package='maze_world_generator',
            executable='maze_generator_node',
            name='maze_generator_node',
            parameters=[params],
            output='screen',
        ),
    ])