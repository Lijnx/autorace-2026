"""Stationary diagnostics only. No DDS agent, runtime or command publisher."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('robocar_hardware')) / 'config'
    sensors = str(config / 'sensors.yaml')
    lane = Path(get_package_share_directory('robocar_lane')) / 'config' / 'lane.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        DeclareLaunchArgument('params_file', default_value=str(lane)),
        Node(
            package='v4l2_camera', executable='v4l2_camera_node', name='v4l2_camera',
            namespace='camera', output='screen', condition=IfCondition(LaunchConfiguration('camera')),
            parameters=[sensors, {'camera_info_url': ParameterValue(
                LaunchConfiguration('camera_info_url'), value_type=str)}],
        ),
        Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
            output='screen', condition=IfCondition(LaunchConfiguration('lidar')),
            parameters=[sensors],
        ),
        Node(
            package='robocar_lane', executable='lane_follower', output='screen',
            parameters=[LaunchConfiguration('params_file'), {'drive': False, 'use_sim_time': False}],
        ),
    ])
