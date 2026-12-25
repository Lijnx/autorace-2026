
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    actions = []

    if arg('start_sim') == 'true':
        if arg('use_sim_time') != 'true':
            raise ValueError('Gazebo requires use_sim_time:=true')

        path = os.path.join(
            get_package_share_directory('robot_bringup'),
            'launch',
            'autorace_2026.launch.py',
        )

        headless = arg('headless') == 'true'
        gz_args = '-v 4 -r '

        if headless:
            gz_args += '-s --headless-rendering '

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments={
                    'rviz': 'false' if headless else 'true',
                    'gz_args': gz_args + 'autorace_2026.sdf',
                }.items(),
            )
        )

        actions.append(
            Node(
                package='lidar_perception',
                executable='fused_map',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        )

        actions.append(
            Node(
                package='lidar_perception',
                executable='trajectory_planner',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'lookahead': 0.50,
                }],
            )
        )

        # Finish-line recognition.
        actions.append(
            Node(
                package='mission_handlers',
                executable='finish_handler',
                name='finish_handler',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        )

    actions.append(
        Node(
            package='robocar_lane',
            executable='lane_follower',
            output='screen',
            parameters=[
                arg('params_file'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'),
                        value_type=bool,
                    ),
                    'drive': ParameterValue(
                        LaunchConfiguration('drive'),
                        value_type=bool,
                    ),
                },
            ],
        )
    )

    actions.append(
        Node(
            package='motion_control',
            executable='motion_control_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'default_mode': 'RAW_CMD',
                'max_speed': 0.40,
                'max_angular_speed': 1.25,
                'accel_limit': 0.5,
                'control_rate_hz': 20.0,
            }],
        )
    )

    return actions


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('robocar_lane'),
        'config',
        'lane.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(name, default_value=value, choices=['true', 'false'])
        for name, value in [
            ('start_sim', 'true'),
            ('headless', 'false'),
            ('use_sim_time', 'true'),
            ('drive', 'false'),
        ]
    ] + [
        DeclareLaunchArgument('params_file', default_value=config),
        OpaqueFunction(function=setup),
    ])

