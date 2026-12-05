"""Full G4 fault trial: system bringup with safety inputs routed through fault_injector.

Example:
  ros2 launch capstone_faults fault_trial.launch.py
  ros2 launch capstone_faults fault_trial.launch.py scan_dropout:=true
  ros2 launch capstone_faults fault_trial.launch.py cmd_mode:=drop
  ros2 launch capstone_faults fault_trial.launch.py cmd_mode:=replay
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_launch = os.path.join(
        get_package_share_directory('capstone_bringup'),
        'launch',
        'start.launch.py',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'g1_method',
            default_value='classical',
            description='G1 method: classical | learned',
        ),
        DeclareLaunchArgument(
            'g2_method',
            default_value='classical',
            description='G2 method: classical | learned',
        ),
        DeclareLaunchArgument(
            'g3_method',
            default_value='classical',
            description='G3 method: classical | learned',
        ),
        DeclareLaunchArgument(
            'g4_method',
            default_value='classical',
            description='G4 method: classical | learned',
        ),
        DeclareLaunchArgument(
            'g5_method',
            default_value='classical',
            description='G5 method: classical | learned (deterministic integration fallback)',
        ),
        DeclareLaunchArgument(
            'scan_dropout',
            default_value='false',
            description='stop forwarding scans to the safety monitor',
        ),
        DeclareLaunchArgument(
            'g4_model_path',
            default_value=os.path.join(
                get_package_share_directory('capstone_control'), 'models', 'ppo_policy.onnx'),
            description='optional G4 ONNX model path for broken-model trials',
        ),
        DeclareLaunchArgument(
            'cmd_mode',
            default_value='forward',
            description='command mode: forward | drop | replay',
        ),

        # Start the relay before the rest of the stack.
        Node(
            package='capstone_faults',
            executable='fault_injector_node',
            name='fault_injector',
            output='screen',
            parameters=[{
                'scan_dropout': ParameterValue(
                    LaunchConfiguration('scan_dropout'),
                    value_type=bool,
                ),
                'cmd_mode': LaunchConfiguration('cmd_mode'),
            }],
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={
                'g1_method': LaunchConfiguration('g1_method'),
                'g2_method': LaunchConfiguration('g2_method'),
                'g3_method': LaunchConfiguration('g3_method'),
                'g4_method': LaunchConfiguration('g4_method'),
                'g5_method': LaunchConfiguration('g5_method'),
                'g4_model_path': LaunchConfiguration('g4_model_path'),
                'safety_scan_topic': '/fault/scan',
                'safety_command_topic': '/fault/cmd_vel_raw',
            }.items(),
        ),
    ])
