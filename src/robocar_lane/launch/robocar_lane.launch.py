import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'),
        value_type=bool,
    )

    actions = []

    # Simulation and simulation-only perception/planning nodes.
    if arg('start_sim') == 'true':
        if arg('use_sim_time') != 'true':
            raise ValueError('Gazebo requires use_sim_time:=true')

        sim_launch = os.path.join(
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
                PythonLaunchDescriptionSource(sim_launch),
                launch_arguments={
                    'rviz': 'false' if headless else 'true',
                    'gz_args': gz_args + 'autorace_2026.sdf',
                }.items(),
            )
        )

        actions.extend([
            Node(
                package='lidar_perception',
                executable='fused_map',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            ),
            Node(
                package='lidar_perception',
                executable='trajectory_planner',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'lookahead': 0.50,
                }],
            ),
        ])

    # Lane following publishes raw commands only when drive:=true.
    actions.append(
        Node(
            package='robocar_lane',
            executable='lane_follower',
            output='screen',
            parameters=[
                arg('params_file'),
                {
                    'use_sim_time': use_sim_time,
                    'drive': ParameterValue(
                        LaunchConfiguration('drive'),
                        value_type=bool,
                    ),
                },
            ],
        )
    )

    # Motion Control starts in HOLD. Mission Manager releases it after GREEN.
    actions.append(
        Node(
            package='motion_control',
            executable='motion_control_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'default_mode': 'HOLD',
                'max_speed': 0.40,
                'max_angular_speed': 1.25,
                'accel_limit': 0.5,
                'control_rate_hz': 20.0,
            }],
        )
    )

    detector_profile = arg('detector_profile')

    detector_config = os.path.join(
        get_package_share_directory('object_detection'),
        'config',
        f'detector_{detector_profile}.yaml',
    )

    # YOLO detector and all mission handlers run in both simulation and robot mode.
    actions.extend([
        Node(
            package='object_detection',
            executable='detector_node',
            name='object_detector',
            output='screen',
            parameters=[
                detector_config,
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='mission_handlers',
            executable='traffic_light_handler',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='mission_handlers',
            executable='barrier_handler',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='mission_handlers',
            executable='parking_handler',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='mission_handlers',
            executable='stop_line_handler',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='mission_handlers',
            executable='finish_handler',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='mission_handlers',
            executable='mission_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'control_rate_hz': 5.0,
                'traffic_timeout': 120.0,
                'start_timeout': 45.0,
                'track_timeout': 240.0,
                'barrier_timeout': 120.0,
                'finish_timeout': 240.0,
                'camera_fault_grace': 3.0,
                'test_start_without_traffic_light': False,
            }],
        ),
    ])

    return actions


def generate_launch_description():
    lane_config = os.path.join(
        get_package_share_directory('lane_vision'),
        'config',
        'lane.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument(
            'drive',
            default_value='false',
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument('params_file', default_value=lane_config),
        DeclareLaunchArgument(
            'detector_profile',
            default_value='simulation',
            choices=['simulation', 'robot'],
        ),
        OpaqueFunction(function=setup),
    ])