"""Consume the rover's public odometry and provide map -> odom."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

my_pkg_share_dir = get_package_share_directory('ugv_slam')


def generate_launch_description():
    """Launch mapping without starting any device or odometry publisher."""
    clock = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        arguments=['-configuration_directory', os.path.join(my_pkg_share_dir, 'config'),
                   '-configuration_basename', 'cartographer.lua'],
        parameters=[clock],
        remappings=[('imu', 'imu/data_raw')],
    )
    occupancy_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
        parameters=[clock],
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        cartographer_node,
        occupancy_node,
    ])
