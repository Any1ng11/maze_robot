import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg      = get_package_share_directory('maze_robot_navigation')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    map_yaml    = LaunchConfiguration('map')
    params_file = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')
    amcl_file   = os.path.join(nav_pkg, 'config', 'amcl.yaml')

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml}],
        output='screen',
    )
    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl',
        parameters=[amcl_file], output='screen',
    )
    lifecycle_map = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['map_server', 'amcl']}],
        output='screen',
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': params_file,
            'autostart': 'true',
        }.items()
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        parameters=[{'use_sim_time': True}], output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value='/tmp/maze_out/maze.yaml'),
        map_server, amcl, lifecycle_map,
        TimerAction(period=3.0, actions=[nav2, rviz]),
    ])