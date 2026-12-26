"""UART bench. No lane follower, arming, enable request or velocity source."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors = Path(get_package_share_directory('robocar_hardware')) / 'launch/sensors.launch.py'
    runtime = Path(get_package_share_directory('robocar_runtime')) / 'launch/bringup.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('ap_estimator_verified', default_value='false',
                              choices=['true', 'false']),
        Node(package='micro_ros_agent', executable='micro_ros_agent', output='screen',
             arguments=['serial', '--dev', '/dev/ttyS3', '-b', '115200', '-v', '4']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sensors)),
                                 launch_arguments={'lidar': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(runtime)),
                                 launch_arguments={
                                     'ap_estimator_verified': LaunchConfiguration('ap_estimator_verified')
                                 }.items()),
    ])
