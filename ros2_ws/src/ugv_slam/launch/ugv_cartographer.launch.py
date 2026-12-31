"""Consume the rover's public odometry and provide map -> odom."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mapping_nodes(context):
    """Select the tracking frame and required sensor streams together."""
    config_dir = os.path.join(get_package_share_directory('ugv_slam'), 'config')
    use_imu = LaunchConfiguration('use_imu').perform(context) == 'true'
    config = 'cartographer_imu.lua' if use_imu else 'cartographer.lua'
    inputs = [('odom', '/odom'), ('scan', '/scan')]
    if use_imu:
        inputs.append(('imu', '/imu/data_raw'))
    clock = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        arguments=['-configuration_directory', config_dir, '-configuration_basename', config],
        parameters=[clock],
        remappings=inputs,
    )
    occupancy_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        parameters=[clock],
    )
    return [cartographer_node, occupancy_node]


def generate_launch_description():
    """Launch mapping without starting any device or odometry publisher."""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock for both nodes during odometry replay'),
        DeclareLaunchArgument('use_imu', default_value='false', choices=['true', 'false'],
                              description='Require /imu/data_raw in addition to /scan and /odom'),
        OpaqueFunction(function=mapping_nodes),
    ])
