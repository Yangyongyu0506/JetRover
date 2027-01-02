"""Localize the Rover on a static grid with AMCL and navigate via Nav2."""

from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import ExecutableInPackage
from ugv_nav.stack import include_nav2, rover_navigation


def amcl(metadata, args):
    """Start the map server and AMCL together under their lifecycle manager."""
    return [include_nav2('localization_launch.py', dict(args, map=str(metadata)))]


def generate_launch_description():
    """Wait for a map-frame /initialpose before navigating."""
    launch = rover_navigation(amcl)
    launch.add_action(DeclareLaunchArgument('use_speaker', default_value='true'))
    announce = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('use_speaker')),
        cmd=[ExecutableInPackage('announce_ready', 'ugv_bringup'), '/speaker_node/navigation'],
        output='screen')
    launch.add_action(GroupAction(
        condition=LaunchConfigurationEquals('mode', 'navigation'), actions=[announce]))
    return launch
