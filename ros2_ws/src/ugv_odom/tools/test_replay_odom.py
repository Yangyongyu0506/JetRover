"""Check that replay assembles one consistent static tree before publishing measurements."""

from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from tf2_msgs.msg import TFMessage


LAUNCH = Path(__file__).resolve().parents[1] / 'launch/replay_odom.launch.py'
REPLAY = runpy.run_path(str(LAUNCH))
recorded_mounts = REPLAY['recorded_mounts']
inputs_ready = REPLAY['inputs_ready']


def test_player_shutdown():
    exited = REPLAY['player_exited']
    context = SimpleNamespace(is_shutdown=False)
    event = SimpleNamespace(returncode=0)
    assert len(exited(event, context)) == 1
    event.returncode = 1
    with pytest.raises(RuntimeError, match='code 1'):
        exited(event, context)
    context.is_shutdown = True
    assert exited(event, context) is None


@pytest.mark.parametrize('source', ['raw', 'fused'])
def test_wait_for_selected_pipeline(source):
    listeners = {topic: ['rosbag2_recorder'] for topic in ('/clock', '/odom/raw', '/odom/fused')}

    def endpoints(topic):
        return [SimpleNamespace(node_name=name) for name in listeners[topic]]

    node = SimpleNamespace(get_subscriptions_info_by_topic=endpoints)
    assert not inputs_ready(node, source)
    listeners['/odom/' + source].append('odom_interface')
    assert not inputs_ready(node, source)
    listeners['/clock'].append('odom_interface')
    if source == 'fused':
        assert not inputs_ready(node, source)
        listeners['/odom/raw'].append('adaptive_odometry')
        assert not inputs_ready(node, source)
        listeners['/clock'].append('adaptive_odometry')
    assert inputs_ready(node, source)
    assert not inputs_ready(node, 'fused' if source == 'raw' else 'raw')


def edge(parent, child, x=0.):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.transform.translation.x = x
    return tf


def load(*transforms):
    with patch.object(rosbag2_py, 'SequentialReader') as reader:
        bag = reader.return_value
        bag.get_all_topics_and_types.return_value = [
            SimpleNamespace(name='/tf_static', type='tf2_msgs/msg/TFMessage'),
            SimpleNamespace(name='/odom/raw', type='nav_msgs/msg/Odometry'),
            SimpleNamespace(name='/scan', type='sensor_msgs/msg/LaserScan'),
        ]
        bag.has_next.side_effect = [True] * len(transforms) + [False]
        bag.read_next.side_effect = [
            ('/tf_static', serialize_message(TFMessage(transforms=[tf])), i * 10**9)
            for i, tf in enumerate(transforms)]
        return recorded_mounts('test')


def test_late_and_repeated_mounts():
    lidar = edge('base_link', 'base_lidar_link', .04)
    base = edge('base_footprint', 'base_link')
    repeated = edge('base_footprint', 'base_link')
    repeated.header.stamp.sec = 2
    assert load(lidar, base, repeated) == [lidar, base]
    with pytest.raises(ValueError, match='Missing'):
        load(base)


@pytest.mark.parametrize('extra', [
    edge('map', 'odom'), edge('odom', 'base_footprint'),
    edge('another_parent', 'base_link'), edge('base_link', 'base_lidar_link', .1),
])
def test_reject_conflicting_frames(extra):
    with pytest.raises(ValueError, match='Unexpected|Conflicting'):
        load(edge('base_footprint', 'base_link'), edge('base_link', 'base_lidar_link'), extra)
