"""Common physical drivers for the preview and the bench."""
import os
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
    camera = {'camera_info_url': ParameterValue(LaunchConfiguration('camera_info_url'), value_type=str)}
    if 'ROBOCAR_CAMERA_FOCUS' in os.environ:
        camera.update(focus_automatic_continuous=False,
                      focus_absolute=int(os.environ['ROBOCAR_CAMERA_FOCUS']))
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_info_url', default_value=''),
        Node(
            package='v4l2_camera', executable='v4l2_camera_node', name='v4l2_camera',
            namespace='camera', output='screen', condition=IfCondition(LaunchConfiguration('camera')),
            parameters=[sensors, camera],
        ),
        Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
            output='screen', condition=IfCondition(LaunchConfiguration('lidar')),
            parameters=[sensors],
        ),
    ])
