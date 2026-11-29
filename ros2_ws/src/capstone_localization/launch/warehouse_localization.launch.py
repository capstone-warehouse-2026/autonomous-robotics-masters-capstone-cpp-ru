"""Load the frozen warehouse map and start classical G1 in simulation."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    map_yaml = Path(get_package_share_directory('capstone_localization')) / 'maps/warehouse-map.yaml'
    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'use_sim_time': True, 'yaml_filename': str(map_yaml)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='warehouse_map_manager',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server']}]),
        Node(package='capstone_localization', executable='localization_node',
             parameters=[{'use_sim_time': True, 'method': 'classical',
                          'initial_x': 0.0, 'initial_y': 0.0, 'initial_yaw': 0.0,
                          'publish_map_tf': True}]),
    ])
