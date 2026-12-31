"""Check Cartographer inputs without opening hardware or starting a ROS graph."""

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import pytest
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py as bag
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from ugv_slam.offline_map import check_grid, prepare_bag, run_mapper, storage, TOPICS


def edge(parent, child):
    """Create an identity transform between two frames."""
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    return tf


def fixture(path, conflict=False):
    """Record a late static tree, motion, an old map correction and unrelated data."""
    writer = bag.SequentialWriter()
    writer.open(storage(path), bag.ConverterOptions('', ''))
    for k, kind in {**TOPICS, '/extra': 'std_msgs/msg/String'}.items():
        writer.create_topic(bag.TopicMetadata(k, kind, 'cdr'))
    transforms = [edge('base_footprint', 'base_link'), edge('base_link', 'base_lidar_link'),
                  edge('base_link', 'base_imu_link')]
    if conflict:
        transforms.append(edge('other', 'base_lidar_link'))
    odom = Odometry()
    odom.header.frame_id = 'odom'
    odom.child_frame_id = 'base_footprint'
    odom.header.stamp.nanosec = 987
    odom.pose.pose.position.x = 1.25
    rows = [
        ('/scan', LaserScan()),
        ('/extra', String(data='excluded')),
        ('/odom', odom),
        ('/imu/data_raw', Imu()),
        ('/tf', TFMessage(transforms=[edge('map', 'odom'), edge('odom', 'base_footprint')])),
        ('/tf_static', TFMessage(transforms=transforms)),
    ]
    for t, (topic, msg) in enumerate(rows):
        writer.write(topic, serialize_message(msg), 1000 + t)
    del writer
    return odom


@pytest.mark.parametrize('imu', [False, True])
def test_inputs(tmp_path, imu):
    """Only recorded local motion and the selected sensors should reach Cartographer."""
    source, target = tmp_path / 'recording', tmp_path / 'normalized'
    odom = fixture(source)
    prepare_bag(source, target, imu)
    reader = bag.SequentialReader()
    reader.open(storage(target), bag.ConverterOptions('', ''))
    rows = []
    while reader.has_next():
        rows.append(reader.read_next())
    assert rows[0][0] == '/tf_static'
    assert len(deserialize_message(rows[0][1], TFMessage).transforms) == 2 + int(imu)
    topics = ['/tf_static', '/scan', '/odom'] + (['/imu'] if imu else []) + ['/tf']
    assert [row[0] for row in rows] == topics
    assert rows[2][2] == 1002
    assert deserialize_message(rows[2][1], Odometry) == odom
    assert deserialize_message(rows[-1][1], TFMessage).transforms == [
        edge('odom', 'base_footprint')]


def test_refuse_conflicts_and_overwrite(tmp_path):
    """Reject changed mounts and preserve previously built maps."""
    source = tmp_path / 'source'
    fixture(source, conflict=True)
    with pytest.raises(ValueError, match='Conflicting'):
        prepare_bag(source, tmp_path / 'target', True)
    with pytest.raises(FileExistsError):
        run_mapper(source, tmp_path, False, 88)


def test_grid(tmp_path):
    """Distinguish an exported grid from a corrupt or empty result."""
    path = tmp_path / 'map.pgm'
    header = b'P5\n# Cartographer map\n2 2\n255\n'
    path.write_bytes(header + bytes([0, 128, 255, 0]))
    check_grid(path)
    for pixels in (bytes(4), bytes([0, 128])):
        path.write_bytes(header + pixels)
        with pytest.raises(ValueError, match='uniform'):
            check_grid(path)
