"""G6 system bringup: one command, seven configurations.

    ros2 launch capstone_bringup system.launch.py config:=C0
    ros2 launch capstone_bringup system.launch.py config:=C6 start_localization:=true ...

The configuration selects the method of each component by parameter only (no source changes):
C0 all classical; C1 learned G1; C2 learned G2; C3 learned G3; C4 learned G4; C5 learned G5;
C6 all learned. The readiness gate holds the mission until every required input is fresh.

A simulator must already be running (make sim-gui / make sim) or the simulator service of
compose.yml. Components that are still placeholders log PLACEHOLDER and are reported by the audit.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG_METHODS = {
    'C0': ('classical', 'classical', 'classical', 'classical', 'classical'),
    'C1': ('learned', 'classical', 'classical', 'classical', 'classical'),
    'C2': ('classical', 'learned', 'classical', 'classical', 'classical'),
    'C3': ('classical', 'classical', 'learned', 'classical', 'classical'),
    'C4': ('classical', 'classical', 'classical', 'learned', 'classical'),
    'C5': ('classical', 'classical', 'classical', 'classical', 'learned'),
    'C6': ('learned', 'learned', 'learned', 'learned', 'learned'),
}


def launch_setup(context, *args, **kwargs):
    config = LaunchConfiguration('config').perform(context)
    if config not in CONFIG_METHODS:
        raise RuntimeError(f"unknown config '{config}': expected one of {sorted(CONFIG_METHODS)}")
    localization, perception, planning, control, mission = CONFIG_METHODS[config]

    stub_localization = LaunchConfiguration('publish_stub_localization').perform(context) == 'true'
    stub_planning = LaunchConfiguration('start_path_stub').perform(context) == 'true'
    placeholders = []
    if stub_localization:
        placeholders += ['g1_sensors', 'g1_localization']
    if stub_planning:
        placeholders.append('g3_planning')
    placeholders += ['g4_control', 'g5_mission']
    placeholder_components = ';'.join(placeholders)

    integration = os.path.join(get_package_share_directory('capstone_integration'), 'launch',
                               'system.launch.py')
    actions = [
        LogInfo(msg=(f"G6 {config}: localization={localization} perception={perception} "
                     f"planning={planning} control={control} mission={mission}")),
        Node(
            package='capstone_bringup',
            executable='readiness_node',
            name='system_readiness',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'timeout_s': LaunchConfiguration('readiness_timeout'),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(integration),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'start_localization': LaunchConfiguration('start_localization'),
                'publish_stub_localization': LaunchConfiguration('publish_stub_localization'),
                'use_warehouse_map': LaunchConfiguration('use_warehouse_map'),
                'publish_map': LaunchConfiguration('publish_map'),
                'jobs_file': LaunchConfiguration('jobs_file'),
                'config_id': config,
                'placeholder_components': placeholder_components,
                'start_planning': LaunchConfiguration('start_planning'),
                'start_path_stub': LaunchConfiguration('start_path_stub'),
                'start_perception': LaunchConfiguration('start_perception'),
                'localization_method': localization,
                'perception_method': perception,
                'planning_method': planning,
                'control_method': control,
                'mission_method': mission,
                'autostart_mission': 'false',
                'episode_id': LaunchConfiguration('episode_id'),
                'results_dir': LaunchConfiguration('results_dir'),
            }.items(),
        ),
    ]
    if control == 'learned':
        actions.append(LogInfo(msg=("WARNING: learned G4 control is not available yet; the "
                                    "placeholder follower runs and the result is not a C4/C6 "
                                    "system result.")))
    if mission == 'learned':
        actions.append(LogInfo(msg=("WARNING: learned G5 dispatch is not available yet; the "
                                    "placeholder mission runs and the result is not a C5/C6 "
                                    "system result.")))
    return actions


def generate_launch_description():
    jobs_map = os.path.join(get_package_share_directory('capstone_integration'), 'config',
                            'jobs_map.csv')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='C0',
                              description='C0..C6: method of each component'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('episode_id', default_value='g6-001'),
        DeclareLaunchArgument('results_dir', default_value='/workspace/results'),
        DeclareLaunchArgument('readiness_timeout', default_value='60.0'),
        DeclareLaunchArgument('start_localization', default_value='false',
                              description='run real G1 localization without the warehouse map'),
        DeclareLaunchArgument('publish_stub_localization', default_value='false',
                              description='the stub publishes sensors/TF only when no real G1'),
        DeclareLaunchArgument('use_warehouse_map', default_value='true',
                              description='nav2 map_server + G1 warehouse localization'),
        DeclareLaunchArgument('publish_map', default_value='false',
                              description='false: map_server owns /map'),
        DeclareLaunchArgument('jobs_file', default_value=jobs_map,
                              description='job manifest in map coordinates'),
        DeclareLaunchArgument('start_planning', default_value='true',
                              description='run real G3 planning'),
        DeclareLaunchArgument('start_path_stub', default_value='false',
                              description='the straight-line planner only when no real G3'),
        DeclareLaunchArgument('start_perception', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
