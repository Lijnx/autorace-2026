"""Stationary diagnostics only. No DDS agent, runtime or command publisher."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors = Path(get_package_share_directory('robocar_hardware')) / 'launch/sensors.launch.py'
    lane = Path(get_package_share_directory('robocar_lane')) / 'config/lane.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('params_file', default_value=str(lane)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sensors))),
        Node(
            package='robocar_lane', executable='lane_follower', output='screen',
            parameters=[LaunchConfiguration('params_file'), {'drive': False, 'use_sim_time': False}],
        ),
    ])
