"""Integration skeleton: one command for the whole autonomy stack.

Requires a running simulator (`make sim-gui` or `make sim` in another terminal, or the
simulator service of compose.yml). Run inside the development container:

    make shell
    ros2 launch capstone_integration system.launch.py
    ros2 launch capstone_integration system.launch.py start_perception:=false episode_id:=dbg-2

Every node that stands in for a group is marked PLACEHOLDER in its log line and in the episode CSV.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('capstone_integration')
    params = os.path.join(share, 'config', 'system.yaml')
    safety_launch = os.path.join(get_package_share_directory('capstone_safety'), 'launch',
                                 'safety.launch.py')
    perception_launch = os.path.join(get_package_share_directory('capstone_perception'), 'launch',
                                     'perception.launch.py')
    planning_launch = os.path.join(get_package_share_directory('capstone_planning'), 'launch',
                                   'planning.launch.py')
    warehouse_launch = os.path.join(get_package_share_directory('capstone_localization'), 'launch',
                                    'warehouse_localization.launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_safety = LaunchConfiguration('start_safety')
    start_perception = LaunchConfiguration('start_perception')
    start_mission = LaunchConfiguration('start_mission')
    start_faults = LaunchConfiguration('start_faults')
    fault = LaunchConfiguration('fault')
    start_path_stub = LaunchConfiguration('start_path_stub')
    start_localization = LaunchConfiguration('start_localization')
    start_planning = LaunchConfiguration('start_planning')
    publish_stub_localization = LaunchConfiguration('publish_stub_localization')
    localization_method = LaunchConfiguration('localization_method')
    perception_method = LaunchConfiguration('perception_method')
    planning_method = LaunchConfiguration('planning_method')
    control_method = LaunchConfiguration('control_method')
    mission_method = LaunchConfiguration('mission_method')
    use_warehouse_map = LaunchConfiguration('use_warehouse_map')
    publish_map = LaunchConfiguration('publish_map')
    jobs_file = LaunchConfiguration('jobs_file')
    config_id = LaunchConfiguration('config_id')
    placeholder_components = LaunchConfiguration('placeholder_components')
    autostart_mission = LaunchConfiguration('autostart_mission')
    episode_id = LaunchConfiguration('episode_id')
    results_dir = LaunchConfiguration('results_dir')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='use /clock from the simulator'),
        DeclareLaunchArgument('start_safety', default_value='true',
                              description='start the real G4 safety monitor'),
        DeclareLaunchArgument('start_perception', default_value='true',
                              description='start the real G2 perception node'),
        DeclareLaunchArgument('start_mission', default_value='true',
                              description='start the placeholder mission node'),
        DeclareLaunchArgument('start_faults', default_value='false',
                              description='start the fault injector (fault suite)'),
        DeclareLaunchArgument('fault', default_value='sensor_dropout',
                              description='sensor_dropout | controller_pause | controller_crash'),
        DeclareLaunchArgument('start_path_stub', default_value='true',
                              description='start the placeholder planner (disable with real G3)'),
        DeclareLaunchArgument('start_localization', default_value='false',
                              description='start the real G1 localization node'),
        DeclareLaunchArgument('publish_stub_localization', default_value='true',
                              description='false when G1 localization is running'),
        DeclareLaunchArgument('start_planning', default_value='false',
                              description='start the real G3 planning node'),
        DeclareLaunchArgument('localization_method', default_value='classical',
                              description='G1 method: classical | learned'),
        DeclareLaunchArgument('perception_method', default_value='classical',
                              description='G2 method: classical | learned'),
        DeclareLaunchArgument('planning_method', default_value='classical',
                              description='G3 method: classical | learned'),
        DeclareLaunchArgument('control_method', default_value='classical',
                              description='G4 label; the placeholder follower is not learned'),
        DeclareLaunchArgument('mission_method', default_value='classical',
                              description='G5 label; the placeholder mission is not learned'),
        DeclareLaunchArgument('use_warehouse_map', default_value='false',
                              description='start nav2 map_server + G1 warehouse localization'),
        DeclareLaunchArgument('publish_map', default_value='true',
                              description='false when nav2 map_server owns /map'),
        DeclareLaunchArgument('jobs_file',
                              default_value=PathJoinSubstitution(
                                  [FindPackageShare('capstone_integration'), 'config', 'jobs.csv']),
                              description='job manifest; jobs_map.csv for warehouse map coordinates'),
        DeclareLaunchArgument('config_id', default_value='SKELETON',
                              description='C0..C6 label written to the episode CSV'),
        DeclareLaunchArgument('placeholder_components',
                              default_value='g1_sensors;g1_localization;g3_planning;g4_control;g5_mission',
                              description='components that are still stubs in this run'),
        DeclareLaunchArgument('autostart_mission', default_value='true',
                              description='start the episode without an external command'),
        DeclareLaunchArgument('episode_id', default_value='stub-001',
                              description='episode identifier written to the result CSV'),
        DeclareLaunchArgument('results_dir', default_value='/workspace/results',
                              description='directory of the result CSV (inside the container)'),

        # PLACEHOLDER G1: sensors, localization, map and TF.
        Node(
            package='capstone_integration',
            executable='world_stub_node',
            name='world_stub',
            output='screen',
            parameters=[params, {
                'use_sim_time': use_sim_time,
                'publish_localization': ParameterValue(publish_stub_localization,
                                                       value_type=bool),
                'publish_map': ParameterValue(publish_map, value_type=bool),
            }],
        ),
        # Real G1 localization with the frozen warehouse map (map_server owns /map).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(warehouse_launch),
            condition=IfCondition(use_warehouse_map),
        ),
        # Real G1 localization: sensors come from the simulator adapter.
        Node(
            package='capstone_localization',
            executable='localization_node',
            name='localization',
            output='screen',
            condition=IfCondition(start_localization),
            parameters=[{
                'use_sim_time': use_sim_time,
                'method': localization_method,
                'initial_x': -8.0,
                'initial_y': 0.0,
                'initial_yaw': 0.0,
            }],
        ),
        # PLACEHOLDER G3: ComputePathToPose action server.
        Node(
            package='capstone_integration',
            executable='path_stub_node',
            name='path_stub',
            output='screen',
            condition=IfCondition(start_path_stub),
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),
        # PLACEHOLDER G4: FollowPath action server publishing /control/cmd_vel_raw.
        Node(
            package='capstone_integration',
            executable='drive_stub_node',
            name='drive_stub',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time, 'method': control_method}],
        ),
        # PLACEHOLDER G5: one fixed job and the episode CSV.
        Node(
            package='capstone_integration',
            executable='mission_stub_node',
            name='mission_stub',
            output='screen',
            condition=IfCondition(start_mission),
            parameters=[params, {
                'use_sim_time': use_sim_time,
                'auto_start': autostart_mission,
                'method': mission_method,
                'config_id': config_id,
                'placeholder_components': placeholder_components,
                'episode_id': episode_id,
                'results_dir': results_dir,
                'jobs_file': jobs_file,
            }],
        ),
        # Fault injector for the fault suite (docs/INTERFACES.md, fault table).
        Node(
            package='capstone_integration',
            executable='fault_injector',
            name='fault_injector',
            output='screen',
            condition=IfCondition(start_faults),
            parameters=[{
                'use_sim_time': use_sim_time,
                'fault': fault,
                'run_id': episode_id,
                'output_dir': PathJoinSubstitution([results_dir, 'faults']),
            }],
        ),

        # Real G4 safety monitor: the only publisher of /cmd_vel.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(safety_launch),
            condition=IfCondition(start_safety),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        # Real G2 perception: /perception/obstacles in odom.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(perception_launch),
            condition=IfCondition(start_perception),
            launch_arguments={'method': perception_method, 'target_frame': 'odom'}.items(),
        ),
        # Real G3 planning: /planning/compute_path action server.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(planning_launch),
            condition=IfCondition(start_planning),
            launch_arguments={'method': planning_method}.items(),
        ),
    ])
