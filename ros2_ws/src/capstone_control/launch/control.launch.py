"""G4 FollowPath server (/control/follow_path) -> /control/cmd_vel_raw.

ros2 launch capstone_control control.launch.py
ros2 launch capstone_control control.launch.py classical_controller:=pure_pursuit
ros2 launch capstone_control control.launch.py use_sim_time:=false

method: classical (MPC by default) | learned (PPO, not in main yet: goals are rejected).
The node compares message stamps with its clock, so use_sim_time must be true with the simulator.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='use /clock of the simulator'),
        DeclareLaunchArgument('method', default_value='classical',
                              description='G4: classical | learned'),
        DeclareLaunchArgument('classical_controller', default_value='mpc',
                              description='for method classical: mpc | pure_pursuit'),
        Node(
            package='capstone_control',
            executable='control_node',
            name='control',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'method': LaunchConfiguration('method'),
                'classical_controller': LaunchConfiguration('classical_controller'),
            }],
        ),
    ])
