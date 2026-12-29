"""Supply the navigation interface from a recording without opening hardware."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def replay(context):
    bag = Path(LaunchConfiguration('bag').perform(context)).expanduser().resolve()
    if not (bag / 'metadata.yaml').is_file():
        raise ValueError(f'Expected a finalized rosbag2 directory, got {bag}')
    source = LaunchConfiguration('odom_source').perform(context)
    nodes = [Node(
        package='ugv_bringup', executable='odom_interface', output='screen',
        parameters=[{'use_sim_time': True, 'odom_source': source}],
    )]
    # Allow-list measurements only. Old bags contain velocity commands and
    # recorded transforms, which would otherwise compete with the live nodes.
    topics = ['/tf_static', '/odom/raw', '/scan', '/imu/data_raw']
    if source == 'fused':
        topics.extend(['/odom/laser', '/vins/odometry', '/vins/health'])
        nodes.append(Node(
            package='ugv_localization', executable='online_fusion', output='screen',
            additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
            parameters=[{'use_sim_time': True}],
        ))
    nodes.append(ExecuteProcess(
        cmd=['ros2', 'bag', 'play', str(bag), '--clock', '200', '--delay', '2',
             '--disable-keyboard-controls', '--topics', *topics],
        output='screen', on_exit=Shutdown(reason='Odometry replay ended'),
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Rover rosbag2 directory'),
        DeclareLaunchArgument('odom_source', default_value='raw', choices=['raw', 'fused'],
                              description='Use chassis odometry or recompute fusion'),
        OpaqueFunction(function=replay),
    ])
