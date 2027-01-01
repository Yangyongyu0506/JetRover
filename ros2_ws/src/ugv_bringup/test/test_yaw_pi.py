"""Exercise the real ROS bridge using a private namespace and a pseudo-terminal."""

import json
import os
from pathlib import Path
import select
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
import pytest
import rclpy


@pytest.mark.parametrize('enabled, deadband, yaw, expected', [
    (True, None, .5, .5), (False, None, .5, .5),
    (True, None, -.1, 0.), (True, 0., -.1, -.1),
])
def test_control_bridge(enabled, deadband, yaw, expected):
    executable = Path(get_package_prefix('ugv_bringup')) / 'lib/ugv_bringup/serial_node'
    namespace = f'/yaw_pi_test_{os.getpid()}_{int(enabled)}'
    master, slave = os.openpty()
    rclpy.init(args=[])
    node = rclpy.create_node('test_control', namespace=namespace)
    commands = node.create_publisher(Twist, 'test_input', 10)
    feedback = []
    node.create_subscription(DiagnosticArray, 'base/motor_control', feedback.append, 10)
    args = [
        str(executable), '--ros-args', '-r', f'__ns:={namespace}',
        '-r', '/tf:=test_tf', '-p', 'vel_topic:=test_input',
        '-p', f'port:={os.ttyname(slave)}', '-p', 'baudrate:=230400',
        '-p', f'use_yaw_pi:={str(enabled).lower()}']
    if deadband is not None:
        args.extend(['-p', f'yaw_deadband:={deadband}'])
    child = subprocess.Popen(args)
    try:
        deadline = time.monotonic() + 8
        while (commands.get_subscription_count() == 0 or
               node.count_publishers('base/motor_control') == 0):
            assert child.poll() is None and time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.05)
        cmd = Twist()
        cmd.angular.z = yaw
        commands.publish(cmd)
        stream = b''
        while stream.count(b'\n') < 3:
            assert select.select([master], [], [], 3)[0]
            stream += os.read(master, 4096)
        frames = [json.loads(line) for line in stream.splitlines()]
        assert [f['T'] for f in frames] == [131, 142, 13]
        assert frames[-1] == dict(T=13, X=0, Z=expected, yaw_pi=enabled)
        # Legacy telemetry must not be reported as a confirmed PI status.
        legacy = b'{"T":1001,"L":0,"R":0}\n'
        for mode, label in enumerate(('bypass', 'fallback', 'active')):
            frame = dict(T=1001, L=-.084, R=.082, yp=mode, tl=-90, tr=90)
            # Two frames in one read must both be consumed without a third write.
            os.write(master, legacy + (json.dumps(frame) + '\n').encode())
            deadline = time.monotonic() + 3
            while len(feedback) <= mode:
                assert time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=.05)
            status = feedback[mode].status[0]
            assert status.message == label
            values = {x.key: float(x.value) for x in status.values}
            assert values == dict(left_target_m_s=-.09, right_target_m_s=.09,
                                  left_measured_m_s=-.084, right_measured_m_s=.082)
        # Only odom_interface may own the vehicle transform.
        assert node.count_publishers('test_tf') == 0
        assert node.count_publishers('odom') == 0
    finally:
        child.terminate()
        child.wait(timeout=5)
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.try_shutdown()
