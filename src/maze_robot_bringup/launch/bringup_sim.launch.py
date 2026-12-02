import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess,
    TimerAction, OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    bringup_pkg = get_package_share_directory('maze_robot_bringup')
    desc_pkg    = get_package_share_directory('maze_robot_description')

    world      = LaunchConfiguration('world').perform(context)
    spawn_yaml = LaunchConfiguration('spawn_yaml').perform(context)
    use_rviz   = LaunchConfiguration('use_rviz').perform(context)

    spawn = {'x': 0.0, 'y': 0.0, 'z': 0.05, 'yaw': 0.0}
    if spawn_yaml and os.path.exists(spawn_yaml):
        with open(spawn_yaml, 'r') as f:
            data = yaml.safe_load(f)
        if data and 'spawn' in data:
            spawn.update(data['spawn'])

    bridge_yaml = os.path.join(bringup_pkg, 'config', 'bridge.yaml')
    ekf_yaml    = os.path.join(bringup_pkg, 'config', 'ekf.yaml')
    rviz_cfg    = os.path.join(desc_pkg, 'rviz', 'robot.rviz')

    gz_sim = ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen')

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, 'launch', 'robot.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'spawn_x':   str(spawn.get('x', 0.0)),
            'spawn_y':   str(spawn.get('y', 0.0)),
            'spawn_yaw': str(spawn.get('yaw', 0.0)),
        }.items()
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_yaml, 'use_sim_time': True}],
        output='screen',
    )

    ekf = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', parameters=[ekf_yaml], output='screen',
    )

    actions = [
        gz_sim,
        TimerAction(period=2.0, actions=[robot_launch, bridge]),
        TimerAction(period=3.0, actions=[ekf]),
    ]

    if use_rviz.lower() == 'true':
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': True}], output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='/tmp/maze_out/maze.world.sdf'),
        DeclareLaunchArgument('spawn_yaml', default_value='/tmp/maze_out/spawn.yaml'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])