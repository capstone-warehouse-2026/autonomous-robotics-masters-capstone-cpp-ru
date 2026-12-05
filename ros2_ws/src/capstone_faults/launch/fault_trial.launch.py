"""Fault relay plus the canonical C0/C6 autonomy launch, with G5 initially idle."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory('capstone_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='C0', choices=['C0', 'C6']),
        DeclareLaunchArgument('manifest', default_value=os.path.join(
            get_package_share_directory('capstone_mission'), 'config', 'demo.yaml')),
        DeclareLaunchArgument('event_log', default_value='/tmp/capstone-fault-events.csv'),
        DeclareLaunchArgument('scan_dropout', default_value='false'),
        DeclareLaunchArgument('cmd_mode', default_value='forward'),
        DeclareLaunchArgument('g4_model_path', default_value=os.path.join(
            get_package_share_directory('capstone_control'), 'models', 'ppo_policy.onnx')),
        Node(
            package='capstone_faults', executable='fault_injector_node',
            name='fault_injector', output='screen', parameters=[{
                'scan_dropout': ParameterValue(LaunchConfiguration('scan_dropout'), value_type=bool),
                'cmd_mode': ParameterValue(LaunchConfiguration('cmd_mode'), value_type=str),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'autonomy.launch.py')),
            launch_arguments={
                'profile': LaunchConfiguration('profile'),
                'manifest': LaunchConfiguration('manifest'),
                'event_log': LaunchConfiguration('event_log'),
                'control_model': LaunchConfiguration('g4_model_path'),
                'mission_autostart': 'false',
                'safety_scan_topic': '/fault/scan',
                'safety_command_topic': '/fault/cmd_vel_raw',
            }.items(),
        ),
    ])
