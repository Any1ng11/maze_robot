import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_pkg = get_package_share_directory('maze_robot_bringup')
    nav_pkg     = get_package_share_directory('maze_robot_navigation')

    map_yaml = LaunchConfiguration('map')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'bringup_sim.launch.py')),
        launch_arguments={
            'world': '/tmp/maze_out/maze.world.sdf',
            'spawn_yaml': '/tmp/maze_out/spawn.yaml',
            'use_rviz': 'false',
        }.items()
    )
    nav_known = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, 'launch', 'known_map_nav.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'map': map_yaml}.items()
    )
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='/tmp/maze_out/maze.yaml'),
        sim, nav_known,
    ])