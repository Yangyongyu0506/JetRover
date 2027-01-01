"""Bring up Nav2 against an editable ugv_nav map, without starting any hardware."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml
from ugv_nav.maps import map_yaml


def start_nav2(context):
    """Resolve the map at launch time and let AMCL own map -> odom."""
    metadata = map_yaml(get_package_share_directory('ugv_nav'),
                        LaunchConfiguration('map_name').perform(context))
    localization = LaunchConfiguration('mode').perform(context) == 'localization'
    filename = 'localization_launch.py' if localization else 'bringup_launch.py'
    launch = Path(get_package_share_directory('nav2_bringup')) / 'launch' / filename
    # Only bringup_launch creates a component container for its included nodes.
    composition = LaunchConfiguration('use_composition').perform(context).lower() == 'true'
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'robot_base_frame': 'base_footprint'})
    args = {
        'map': str(metadata),
        'params_file': params,
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'autostart': LaunchConfiguration('autostart'),
        'use_composition': str(composition and not localization),
        'slam': 'False',
    }
    return [
        LogInfo(msg=f'Nav2 map: {metadata}'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
                                 launch_arguments=args.items()),
    ]


def generate_launch_description():
    """Start localization alone or localization and navigation together."""
    params = Path(get_package_share_directory('nav2_bringup')) / 'params' / 'nav2_params.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='home',
                              description='Directory under ugv_nav/map'),
        DeclareLaunchArgument('mode', default_value='navigation',
                              choices=['navigation', 'localization']),
        DeclareLaunchArgument('params_file', default_value=str(params)),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='True',
                              choices=['True', 'False', 'true', 'false'],
                              description='Use a shared container in navigation mode'),
        OpaqueFunction(function=start_nav2),
    ])
