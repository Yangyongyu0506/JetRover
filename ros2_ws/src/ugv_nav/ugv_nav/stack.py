"""Common Nav2 navigation servers and arguments for both localizers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml
from ugv_nav.maps import map_with_origin


def include_nav2(filename, args):
    """Scope Nav2 arguments and send recovery commands through the same smoother."""
    path = Path(get_package_share_directory('nav2_bringup')) / 'launch' / filename
    return GroupAction(actions=[
        SetRemap(src='behavior_server:cmd_vel', dst='cmd_vel_nav'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                 launch_arguments=args.items()),
    ])


def _start(context, localize):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory('ugv_nav')
    metadata, (x, y, yaw) = map_with_origin(share, value('map_name'))
    navigate = value('mode') == 'navigation'
    compose = navigate and value('use_composition').lower() == 'true'
    sim = value('use_sim_time').lower() == 'true'
    params = RewrittenYaml(
        source_file=value('params_file'),
        param_rewrites={'robot_base_frame': 'base_footprint', 'use_sim_time': str(sim),
                        'yaml_filename': str(metadata)},
        convert_types=True).perform(context)
    args = {
        'params_file': params, 'use_sim_time': str(sim),
        'autostart': value('autostart'), 'use_composition': str(compose),
        'container_name': 'nav2_container',
    }
    actions = [
        LogInfo(msg=f'Nav2 map: {metadata}. Set /initialpose in map before /goal_pose.'),
        # Expose the grid's origin to Foxglove before localization. Only the
        # selected localizer may connect the map and odometry trees.
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_grid_origin_tf', output='screen', parameters=[{'use_sim_time': sim}],
             arguments=['--frame-id', 'map', '--child-frame-id', 'map_grid_origin',
                        '--x', str(x), '--y', str(y), '--yaw', str(yaw)]),
    ]
    if compose:
        # The nested costmap nodes also read the container's parameter file.
        actions.append(Node(
            package='rclcpp_components', executable='component_container_mt',
            name=args['container_name'], output='screen', parameters=[
                params, {'autostart': args['autostart'].lower() == 'true'}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
    actions.extend(localize(metadata, args))
    if navigate:
        actions.append(include_nav2('navigation_launch.py', args))
    return actions


def rover_navigation(localize):
    """Build a navigation launch that consumes the existing /scan, /odom and TF."""
    config = Path(get_package_share_directory('ugv_nav')) / 'config' / 'nav2.yaml'
    boolean = ['true', 'false', 'True', 'False']
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='home',
                              description='Directory under ugv_nav/map'),
        DeclareLaunchArgument('mode', default_value='navigation',
                              choices=['navigation', 'localization']),
        DeclareLaunchArgument('params_file', default_value=str(config)),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=boolean,
                              description='Use /clock and external sensors only'),
        DeclareLaunchArgument('autostart', default_value='true', choices=boolean),
        DeclareLaunchArgument('use_composition', default_value='True', choices=boolean),
        OpaqueFunction(function=_start, args=[localize]),
    ])
