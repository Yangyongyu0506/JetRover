"""Navigate with a frozen Cartographer pose graph and its matching Nav2 grid."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, Shutdown
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage
from ugv_nav.maps import map_state
from ugv_nav.stack import rover_navigation


def stop_if_needed(event, context):
    """Stop navigation if a localization process exits outside normal shutdown."""
    if not context.is_shutdown:
        return [Shutdown(reason=f'{event.process_name} stopped')]


def cartographer(metadata, args):
    """Serve the PGM once and localize against the frozen state on /initialpose."""
    state = map_state(metadata)
    directory = str(Path(get_package_share_directory('ugv_nav')) / 'config')
    basename = 'cartographer_localization.lua'
    clock = {'use_sim_time': args['use_sim_time'].lower() == 'true'}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[args['params_file'], clock,
                                          {'yaml_filename': str(metadata)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen', parameters=[clock, {
                 'autostart': args['autostart'].lower() == 'true',
                 'node_names': ['map_server'],
             }]),
        # gflags requires the value in the same argument for a boolean flag.
        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer_node', output='screen', parameters=[clock],
             arguments=['-configuration_directory', directory,
                        '-configuration_basename', basename,
                        '-load_state_filename', str(state), '-load_frozen_state=true',
                        '-start_trajectory_with_default_topics=false'],
             on_exit=stop_if_needed),
        Node(package='ugv_nav', executable='cartographer_initial_pose',
             on_exit=stop_if_needed,
             output='screen', parameters=[clock, {
                 'configuration_directory': directory,
                 'configuration_basename': basename,
             }]),
    ]


def generate_launch_description():
    """Start pure localization without running SLAM or a second grid publisher."""
    launch = rover_navigation(cartographer)
    launch.add_action(DeclareLaunchArgument('use_speaker', default_value='true'))
    announce = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('use_speaker')),
        cmd=[ExecutableInPackage('announce_ready', 'ugv_bringup'), '/speaker_node/navigation'],
        output='screen')
    launch.add_action(GroupAction(
        condition=LaunchConfigurationEquals('mode', 'navigation'), actions=[announce]))
    return launch
