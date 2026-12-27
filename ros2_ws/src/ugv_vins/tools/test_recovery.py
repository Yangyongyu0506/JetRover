#!/usr/bin/env python3
"""Exercise stereo VIO on isolated ROS topics with recorded OAK data."""

import argparse
from collections import Counter
from contextlib import closing
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String


INPUTS = {'/oak/left/image_rect': Image, '/oak/right/image_rect': Image, '/oak/imu/data': Imu}


def playback(db, pubs, motion=False):
    topics = {i: k for i, k in db.execute('SELECT id,name FROM topics') if k in INPUTS}
    assert len(topics) == 3
    origin = db.execute('SELECT min(timestamp) FROM messages').fetchone()[0]
    first, last = (95, 132) if motion else (0, 19)
    query = ('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (?,?,?) '
             'AND timestamp >= ? AND timestamp < ? ORDER BY timestamp')
    start = time.monotonic()
    injected = False
    for i, ns, blob in db.execute(query, (*topics, origin+first*10**9, origin+last*10**9)):
        topic = topics[i]
        t = (ns-origin)*1e-9
        msg = deserialize_message(blob, INPUTS[topic])
        if motion:
            if topic != '/oak/imu/data' and 102.7 < t < 103.6:
                memoryview(msg.data)[:] = bytes(len(msg.data))
        elif topic == '/oak/imu/data':
            if t < .6:
                msg.angular_velocity.z = .25
            if t >= 4.4 and not injected:
                msg.linear_acceleration.x = float('nan')
                injected = True
            if 11.9 < t < 12.12:
                continue
            if 15.4 < t < 15.46:
                msg.linear_acceleration.z = 65.
        elif 7.9 < t < 8.5:
            memoryview(msg.data)[:] = bytes(len(msg.data))
        time.sleep(max(0, start+t-first-time.monotonic()))
        pubs[topic].publish(msg)
    time.sleep(.4)
    return origin*1e-9


def check_motion(health, poses, predictions, origin):
    # The reliability bag is stationary from 95 to 101.9 s, then the rover
    # spins continuously until 124 s. A synthetic outage in mid-turn requires
    # another safe acquisition before the next stationary interval.
    reasons = Counter(m['reason'] for m in health if m['state'] == 'reset')
    assert set(reasons) == {'lost_tracks'}, reasons
    resets = [m['stamp']-origin for m in health if m['state'] == 'reset']
    # Inject before the naturally weak 104 s region. Ensure that the fault
    # actually interrupted a publishing estimator, not a pending restart.
    assert 102.7 < resets[0] < 103.6, resets
    epochs = {m['epoch'] for m in health if m['state'] == 'tracking'}
    assert len(epochs) >= 2, epochs
    assert any(m['reason'] == 'motion_validating' for m in health)
    for stream in (poses, predictions):
        times = [m.header.stamp.sec+m.header.stamp.nanosec*1e-9-origin for m in stream]
        speeds = [math.hypot(v.x, v.y, v.z) for v in (m.twist.twist.linear for m in stream)]
        print('Turn samples', len(times), 'peak speed', max(speeds))
        assert 96 < times[0] < 101 and times[-1] > 120
        assert all(y > x for x, y in zip(times, times[1:]))
        assert all(v < .5 for v in speeds)
        assert any(102.1 < t < 102.7 for t in times)
        assert not any(103.1 < t < 104.5 for t in times)
        assert any(104.5 < t < 118 for t in times)


def run(folder, bag, motion=False):
    namespace = '/vio_test_' + str(os.getpid())
    config = Path(get_package_share_directory('ugv_vins')) / 'config'
    for name in ('left.yaml', 'right.yaml'):
        shutil.copyfile(config / name, folder / name)
    settings = folder / 'settings.yaml'
    settings.write_text((config / 'vio.yaml').read_text().replace('@OUTPUT@', str(folder)))
    binary = Path(get_package_prefix('vins')) / 'lib/vins/vins_node'
    args = [str(binary), str(settings), '--ros-args', '-r', '__ns:='+namespace,
            '-p', 'rover_guard:=true', '-p', 'oak_rectified:=true']
    node = rclpy.create_node('recovery_probe', namespace=namespace)
    pubs = {}
    for topic, kind in INPUTS.items():
        args.extend(['-r', topic+':='+namespace+topic])
        pubs[topic] = node.create_publisher(kind, namespace+topic, qos_profile_sensor_data)
    health, poses, predictions = [], [], []
    node.create_subscription(String, 'health', lambda x: health.append(json.loads(x.data)), 100)
    node.create_subscription(Odometry, 'odometry', poses.append, qos_profile_sensor_data)
    node.create_subscription(Odometry, 'imu_propagate', predictions.append, qos_profile_sensor_data)
    worker = threading.Thread(target=rclpy.spin, args=(node,))
    process = subprocess.Popen(args)
    worker.start()
    try:
        for _ in range(100):
            if all(p.get_subscription_count() == 1 for p in pubs.values()):
                break
            time.sleep(.1)
        else:
            raise RuntimeError('No isolated estimator subscriptions')
        db_path = next(bag.glob('*.db3')).resolve()
        with closing(sqlite3.connect(db_path.as_uri()+'?mode=ro', uri=True)) as db:
            origin = playback(db, pubs, motion)
        assert process.poll() is None
    finally:
        process.send_signal(signal.SIGINT)
        rclpy.shutdown()
        worker.join(timeout=3)
        node.destroy_node()
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise
    faults = Counter(m['reason'] for m in health if m['state'] == 'reset')
    epochs = {m['epoch'] for m in health if m['state'] == 'tracking'}
    print('Resets', faults, 'validated epochs', sorted(epochs))
    assert process.returncode == 0
    assert all(math.isfinite(m['stamp']) and m['stamp'] > 0 for m in health)
    if motion:
        check_motion(health, poses, predictions, origin)
        return
    assert faults == {'invalid_imu': 2, 'lost_tracks': 1, 'imu_gap': 1}, faults
    assert epochs == set(range(5)), epochs
    for stream in (poses, predictions):
        times = [m.header.stamp.sec+m.header.stamp.nanosec*1e-9-origin for m in stream]
        speeds = [math.hypot(v.x, v.y, v.z) for v in (m.twist.twist.linear for m in stream)]
        print('Samples', len(times), 'peak speed', max(speeds))
        assert times[0] > 2 and times[-1] > 18
        assert all(y > x for x, y in zip(times, times[1:]))
        assert all(v < .2 for v in speeds)
        for fault in (4.4, 7.9, 11.9, 15.4):
            assert not any(fault+.35 < t < fault+1.5 for t in times)
            assert any(fault+1.5 < t < fault+3.45 for t in times)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--motion', action='store_true',
                        help='Use 95–132 s of the vins_reliability_01 bag for a spin recovery test')
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID='85', ROS_LOCALHOST_ONLY='1', OMP_NUM_THREADS='1',
                      OPENBLAS_NUM_THREADS='1')
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(tmp), args.bag, args.motion)
