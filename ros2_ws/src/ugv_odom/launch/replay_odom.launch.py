"""Supply the navigation interface from a recording without opening hardware."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from rclpy.serialization import deserialize_message
import rosbag2_py
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster


def recorded_mounts(bag):
    """Collect the recorded extrinsics even when the recorder discovered them late."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    required = {'/tf_static': 'tf2_msgs/msg/TFMessage', '/odom/raw': 'nav_msgs/msg/Odometry',
                '/scan': 'sensor_msgs/msg/LaserScan'}
    for topic, kind in required.items():
        if types.get(topic) != kind:
            raise ValueError(f'Expected {topic} with type {kind}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    mounts = {}
    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            child, parent = tf.child_frame_id, tf.header.frame_id
            if child in ('map', 'odom', 'base_footprint') or parent in ('map', 'odom'):
                raise ValueError(f'Unexpected static navigation frame {parent} -> {child}')
            old = mounts.setdefault(child, tf)
            if old.header.frame_id != parent or old.transform != tf.transform:
                raise ValueError(f'Conflicting recorded transforms for {child}')
    for child, parent in [('base_link', 'base_footprint'), ('base_lidar_link', 'base_link')]:
        if child not in mounts or mounts[child].header.frame_id != parent:
            raise ValueError(f'Missing {parent} -> {child} in /tf_static')
    return list(mounts.values())


def replay(context):
    bag = Path(LaunchConfiguration('bag').perform(context)).expanduser().resolve()
    if not (bag / 'metadata.yaml').is_file():
        raise ValueError(f'Expected a finalized rosbag2 directory, got {bag}')
    # The launch node owns the latched publisher for the lifetime of this replay.
    # A single TFMessage also serves listeners that join after the first scan.
    mounts = recorded_mounts(bag)
    StaticTransformBroadcaster(get_ros_node(context)).sendTransform(mounts)
    source = LaunchConfiguration('odom_source').perform(context)
    nodes = [Node(
        package='ugv_bringup', executable='odom_interface', output='screen',
        parameters=[{'use_sim_time': True, 'odom_source': source}],
    )]
    # Allow-list measurements only. Old bags contain velocity commands and
    # recorded transforms, which would otherwise compete with the live nodes.
    topics = ['/odom/raw', '/scan', '/imu/data_raw']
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
