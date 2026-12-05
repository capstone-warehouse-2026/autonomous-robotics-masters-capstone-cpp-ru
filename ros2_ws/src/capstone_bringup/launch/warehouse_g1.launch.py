"""nav2 map_server + G1 localization with a selectable method.

    ros2 launch capstone_bringup warehouse_g1.launch.py method:=classical
    ros2 launch capstone_bringup warehouse_g1.launch.py method:=learned

The frozen warehouse map is anchored at the robot start: map(0,0) = Webots(-8,0).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_yaml = Path(get_package_share_directory('capstone_localization')) / 'maps/warehouse-map.yaml'
    method = LaunchConfiguration('method')
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='classical',
                              description='classical | learned'),
        DeclareLaunchArgument('map_yaml', default_value=str(map_yaml)),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('performance_output', default_value=''),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map_yaml')}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='warehouse_map_manager',
            parameters=[{'use_sim_time': True, 'autostart': True,
                         'node_names': ['map_server']}],
        ),
        Node(
            package='capstone_localization',
            executable='localization_node',
            name='localization',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'method': method,
                'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
                'performance_output': ParameterValue(LaunchConfiguration('performance_output'), value_type=str),
                'initial_x': 0.0,
                'initial_y': 0.0,
                'initial_yaw': 0.0,
                'publish_map_tf': True,
            }],
        ),
    ])
