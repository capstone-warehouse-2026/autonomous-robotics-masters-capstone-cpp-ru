"""Загрузить зафиксированную карту склада и запустить выбранный метод G1 в симуляции."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from pathlib import Path


def generate_launch_description():
    map_yaml = Path(get_package_share_directory('capstone_localization')) / 'maps/warehouse-map.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='classical',
                              choices=['classical', 'learned'],
                              description='G1 localization method'),
        DeclareLaunchArgument('model_path', default_value='',
                              description='G1_MLP_V1 model override; empty uses the packaged covariance MLP'),
        DeclareLaunchArgument('covariance_scale', default_value='1.0',
                              description='Positive fixed covariance scale selected on validation'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'use_sim_time': True, 'yaml_filename': str(map_yaml)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='warehouse_map_manager',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server']}]),
        Node(package='capstone_localization', executable='localization_node',
             parameters=[{'use_sim_time': True,
                          'method': LaunchConfiguration('method'),
                          'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
                          'covariance_scale': ParameterValue(LaunchConfiguration('covariance_scale'), value_type=float),
                          'initial_x': 0.0, 'initial_y': 0.0, 'initial_yaw': 0.0,
                          'publish_map_tf': True}]),
    ])
