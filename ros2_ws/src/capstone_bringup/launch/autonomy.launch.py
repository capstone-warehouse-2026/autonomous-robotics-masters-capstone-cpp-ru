"""Общая конфигурация автономии; требует настоящих серверов и датчиков G1–G4."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def launch_components(context):
    """Выбор профиля происходит до запуска узлов и остаётся неизменным в эпизоде."""
    bringup = get_package_share_directory('capstone_bringup')
    with open(os.path.join(bringup, 'config', 'profiles.yaml'), encoding='utf-8') as stream:
        profiles = yaml.safe_load(stream)
    methods = profiles[LaunchConfiguration('profile').perform(context)]
    planning = get_package_share_directory('capstone_planning')
    perception = get_package_share_directory('capstone_perception')
    safety = get_package_share_directory('capstone_safety')
    mission = get_package_share_directory('capstone_mission')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            bringup, 'launch', 'warehouse_g1.launch.py')),
            launch_arguments={
                'method': methods[0],
                'model_path': LaunchConfiguration('localization_model'),
                'map_yaml': LaunchConfiguration('map_yaml'),
                'performance_output': LaunchConfiguration('localization_performance_output'),
            }.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            perception, 'launch', 'perception.launch.py')),
            launch_arguments={'method': methods[1], 'target_frame': 'odom'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            planning, 'launch', 'planning.launch.py')),
            launch_arguments={'method': methods[2]}.items()),
        Node(package='capstone_control', executable='control_node',
             parameters=[{'use_sim_time': True, 'method': methods[3],
                          'model_path': ParameterValue(LaunchConfiguration('control_model'), value_type=str),
                          'ppo_recovery_enabled': ParameterValue(
                              LaunchConfiguration('ppo_recovery_enabled'), value_type=bool),
                          'performance_output': ParameterValue(
                              LaunchConfiguration('control_performance_output'), value_type=str)}],
             output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            safety, 'launch', 'safety.launch.py')),
            launch_arguments={
                'scan_input_topic': LaunchConfiguration('safety_scan_topic'),
                'command_input_topic': LaunchConfiguration('safety_command_topic'),
            }.items()),
        Node(package='capstone_mission', executable='mission_node', output='screen',
             parameters=[os.path.join(mission, 'config', 'mission.yaml'), {
                 'use_sim_time': True,
                 'method': methods[4],
                 'autostart': ParameterValue(LaunchConfiguration('mission_autostart'), value_type=bool),
                 'manifest_path': LaunchConfiguration('manifest').perform(context),
                 'event_log': LaunchConfiguration('event_log').perform(context),
                 'require_safety': True,
             }]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='C0',
                              choices=['C0', 'C1', 'C2', 'C3', 'C4', 'C5', 'C6']),
        DeclareLaunchArgument('localization_model', default_value=''),
        DeclareLaunchArgument('control_model', default_value=os.path.join(
            get_package_share_directory('capstone_control'), 'models', 'ppo_policy.onnx')),
        DeclareLaunchArgument('safety_scan_topic', default_value='/sensors/scan'),
        DeclareLaunchArgument('safety_command_topic', default_value='/control/cmd_vel_raw'),
        DeclareLaunchArgument('mission_autostart', default_value='true'),
        DeclareLaunchArgument('ppo_recovery_enabled', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('localization_performance_output', default_value=''),
        DeclareLaunchArgument('control_performance_output', default_value=''),
        DeclareLaunchArgument('map_yaml', default_value=os.path.join(
            get_package_share_directory('capstone_localization'), 'maps', 'warehouse-map.yaml')),
        DeclareLaunchArgument('manifest', description='Файл заявок и станций эпизода'),
        DeclareLaunchArgument('event_log', default_value='/tmp/capstone-events.csv'),
        OpaqueFunction(function=launch_components),
    ])
