"""Selectable system launch: map + G1, G2, G3, the G4 FollowPath server and the safety monitor.

    ros2 launch capstone_bringup start.launch.py \
        g1_method:=classical g2_method:=learned g3_method:=classical g4_method:=classical

G5 (mission) is not started until its node is in main; the launcher window shows it as
unavailable. Safety is method-independent and always runs.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    g1_launch = os.path.join(get_package_share_directory('capstone_bringup'), 'launch',
                             'warehouse_g1.launch.py')
    perception_launch = os.path.join(get_package_share_directory('capstone_perception'), 'launch',
                                     'perception.launch.py')
    planning_launch = os.path.join(get_package_share_directory('capstone_planning'), 'launch',
                                   'planning.launch.py')
    control_launch = os.path.join(get_package_share_directory('capstone_control'), 'launch',
                                  'control.launch.py')
    safety_launch = os.path.join(get_package_share_directory('capstone_safety'), 'launch',
                                 'safety.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('g1_method', default_value='classical',
                              description='G1: classical | learned'),
        DeclareLaunchArgument('g2_method', default_value='classical',
                              description='G2: classical | learned'),
        DeclareLaunchArgument('g3_method', default_value='classical',
                              description='G3: classical | learned'),
        DeclareLaunchArgument('g4_method', default_value='classical',
                              description='G4: classical (MPC) | learned (PPO, not in main yet)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(g1_launch),
            launch_arguments={'method': LaunchConfiguration('g1_method')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(perception_launch),
            launch_arguments={'method': LaunchConfiguration('g2_method'),
                              'target_frame': 'odom'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(planning_launch),
            launch_arguments={'method': LaunchConfiguration('g3_method')}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(control_launch),
            launch_arguments={'method': LaunchConfiguration('g4_method')}.items(),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(safety_launch)),
    ])
