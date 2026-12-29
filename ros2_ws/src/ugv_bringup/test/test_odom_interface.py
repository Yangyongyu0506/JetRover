"""Exercise the installed interface without hardware or the robot's real TF and clock."""

import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


EXECUTABLE = Path(get_package_prefix('ugv_bringup')) / 'lib/ugv_bringup/odom_interface'


def sample(sec, ns, x=1.0):
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, ns
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_footprint'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = -.3
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = .6, .8
    msg.twist.twist.linear.x, msg.twist.twist.angular.z = .15, -.4
    msg.pose.covariance[0], msg.twist.covariance[35] = .123, .045
    return msg


@pytest.mark.parametrize('source,other', [('raw', 'fused'), ('fused', 'raw')])
def test_single_authority(source, other):
    """Select one stream and preserve its complete messages across a simulated clock seek."""
    rclpy.init(args=[])
    ns = f'/interface_test_{os.getpid()}_{source}'
    node = rclpy.create_node('probe', namespace=ns)
    selected = node.create_publisher(Odometry, 'odom/' + source, 20)
    ignored = node.create_publisher(Odometry, 'odom/' + other, 20)
    clock = node.create_publisher(Clock, 'test_clock', 10)
    output, transforms = [], []
    node.create_subscription(Odometry, 'odom', output.append, 10)
    node.create_subscription(TFMessage, 'test_tf', transforms.append, 10)
    child = subprocess.Popen([
        str(EXECUTABLE), '--ros-args', '-r', f'__ns:={ns}',
        '-r', '/tf:=test_tf', '-r', '/clock:=test_clock',
        '-p', 'use_sim_time:=true', '-p', f'odom_source:={source}'])

    def wait_for(ready, tick=None):
        deadline = time.monotonic() + 6
        while not ready():
            assert child.poll() is None and time.monotonic() < deadline
            if tick:
                tick()
            rclpy.spin_once(node, timeout_sec=.03)

    def send_with_clock(msg, count):
        # Discovery on the two DDS channels may complete in either order.
        def tick():
            clock.publish(Clock(clock=msg.header.stamp))
            selected.publish(msg)
        wait_for(lambda: min(len(output), len(transforms)) >= count, tick)

    try:
        wait_for(lambda: selected.get_subscription_count() and clock.get_subscription_count()
                 and node.count_publishers('odom') and node.count_publishers('test_tf'))
        first = sample(42, 500000000)
        send_with_clock(first, 1)
        assert ignored.get_subscription_count() == 0
        assert node.count_publishers('cmd_vel') == 0
        ignored.publish(sample(42, 501000000, 20.))
        selected.publish(first)
        selected.publish(sample(42, 499000000))
        selected.publish(sample(43, 0))
        bad = sample(42, 502000000)
        bad.header.frame_id = 'map'
        selected.publish(bad)
        bad = sample(42, 503000000)
        bad.child_frame_id = 'base_link'
        selected.publish(bad)
        bad = sample(42, 504000000)
        bad.pose.pose.orientation.w = 0.
        selected.publish(bad)
        bad = sample(42, 505000000)
        bad.twist.twist.angular.z = float('nan')
        selected.publish(bad)
        bad = sample(42, 506000000)
        bad.pose.covariance[0] = float('inf')
        selected.publish(bad)
        second = sample(42, 510000000, 1.1)
        selected.publish(second)
        wait_for(lambda: min(len(output), len(transforms)) >= 2)

        # Advancing just the clock cannot produce odometry or refresh old transforms.
        until = time.monotonic() + .35
        wait_for(lambda: time.monotonic() >= until,
                 lambda: clock.publish(Clock(clock=sample(44, 0).header.stamp)))
        selected.publish(sample(43, 600000000))
        third = sample(44, 0, 1.2)
        send_with_clock(third, 3)
        rewind = sample(12, 0, -2.)
        send_with_clock(rewind, 4)
        assert output == [first, second, third, rewind]
        assert len(transforms) == len(output)
        for msg, packet in zip(output, transforms):
            tf, = packet.transforms
            assert (tf.header, tf.child_frame_id) == (msg.header, msg.child_frame_id)
            p, v = msg.pose.pose.position, tf.transform.translation
            assert (p.x, p.y, p.z) == (v.x, v.y, v.z)
            assert msg.pose.pose.orientation == tf.transform.rotation
    finally:
        child.terminate()
        child.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('arguments', [['-p', 'odom_source:=laser'], ['-r', 'odom:=odom/raw']])
def test_invalid_selection(arguments):
    """Reject incompatible sources and accidental feedback loops at startup."""
    result = subprocess.run([str(EXECUTABLE), '--ros-args', '-r', '/tf:=test_tf',
                             '-r', f'__ns:=/bad_selection_{os.getpid()}', *arguments],
                            capture_output=True, timeout=8)
    assert result.returncode == 1
