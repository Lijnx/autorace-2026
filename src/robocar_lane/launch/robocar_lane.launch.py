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
        path = os.path.join(get_package_share_directory('robot_bringup'),
                            'launch', 'autorace_2026.launch.py')
        headless = arg('headless') == 'true'
        gz_args = '-r '
        if headless:
            # With WSLg the server can render via GLX/D3D12 without a GUI.
            gz_args += '-s ' if os.environ.get('DISPLAY') else '-s --headless-rendering '
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={
                'rviz': 'false' if headless else 'true',
                'gz_args': gz_args + 'autorace_2026.sdf',
            }.items(),
        ))
    race = arg('race') == 'true'
    parking = arg('parking') == 'true'
    if parking and not race:
        raise ValueError('parking:=true requires race:=true')
    profiles = []
    if race:
        profiles.append(os.path.join(get_package_share_directory('robocar_lane'),
                                     'config', 'race.yaml'))
        clock = {'use_sim_time': arg('use_sim_time') == 'true'}
        profile = 'simulation' if clock['use_sim_time'] else 'robot'
        if profile == 'robot':
            profiles.append(os.path.join(get_package_share_directory('robocar_lane'),
                                         'config', 'race_robot.yaml'))
        detector = os.path.join(get_package_share_directory('object_detection'),
                                'config', f'detector_{profile}.yaml')
        actions.extend([
            Node(package='object_detection', executable='detector_node', output='screen',
                 parameters=[detector, clock, {'backend': arg('backend')}]),
            Node(package='motion_control', executable='motion_control_node', output='screen',
                 parameters=[clock, {'drive': arg('drive') == 'true', 'parking': parking}]),
        ])
    actions.append(Node(
        package='robocar_lane', executable='lane_follower', output='screen',
        parameters=[arg('params_file'), *profiles, {
            'race': race,
            'parking': parking,
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'drive': ParameterValue(LaunchConfiguration('drive'), value_type=bool),
        }],
    ))
    return actions


def generate_launch_description():
    config = os.path.join(get_package_share_directory('robocar_lane'), 'config', 'lane.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(name, default_value=value, choices=['true', 'false'])
        for name, value in [('start_sim', 'true'), ('headless', 'false'),
                            ('use_sim_time', 'true'), ('drive', 'false'), ('race', 'false'),
                            ('parking', 'false')]
    ] + [
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('backend', default_value='opencv', choices=['opencv', 'hybrid']),
        OpaqueFunction(function=setup),
    ])
