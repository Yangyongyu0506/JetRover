#!/usr/bin/env python3
"""Recompute VIO from the OAK topics of a SQLite bag at 1x, on localhost."""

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
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String
import yaml


INPUT = {'/oak/left/image_rect': Image, '/oak/right/image_rect': Image, '/oak/imu/data': Imu}
OUTPUT = {'health': String, 'odometry': Odometry, 'imu_propagate': Odometry}


def type_name(kind):
    return kind.__module__.split('.')[0] + '/msg/' + kind.__name__


def stream(folder, meta, start, stop):
    """Read only the allowlisted topics, in recorded arrival order."""
    last = start
    for name in meta['relative_file_paths']:
        uri = (folder/name).resolve().as_uri() + '?mode=ro'
        with closing(sqlite3.connect(uri, uri=True)) as db:
            ids = {i: t for i, t, k in db.execute('SELECT id,name,type FROM topics')
                   if t in INPUT and k == type_name(INPUT[t])}
            if not ids:
                continue
            slots = ','.join('?' for _ in ids)
            query = (f'SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN ({slots}) '
                     'AND timestamp>=? AND timestamp<? ORDER BY timestamp,id')
            for stamp, i, blob in db.execute(query, (*ids, start, stop)):
                if stamp < last:
                    raise ValueError('Overlapping SQLite fragments')
                last = stamp
                yield stamp, ids[i], blob


def stop_node(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            raise


def check_deadline(args, target, elapsed, topic, stage):
    """Do not feed a burst of backlogged frames into the estimator."""
    delay_ms = (time.monotonic_ns() - target) * 1e-6
    if delay_ms > args.max_lateness_ms:
        failure = dict(topic=topic, stage=stage, bag_elapsed_s=elapsed,
                       delay_ms=delay_ms, limit_ms=args.max_lateness_ms)
        (args.output/'input_failure.json').write_text(json.dumps(failure, indent=2))
        raise RuntimeError(f'Replay fell behind by {delay_ms:.1f} ms at {elapsed:.3f} s. '
                           'Use a new output folder and retry with lower host load.')
    return delay_ms


def replay(node, args, meta, origin, start, stop, writer):
    ns = f'/replay_{os.getpid()}'
    pubs = {key: node.create_publisher(kind, ns+key, qos_profile_sensor_data)
            for key, kind in INPUT.items()}
    counts = Counter()
    clock = None

    def callback(key):
        def record(blob):
            if clock is not None:
                # Map replay receipt time back to the bag clock. Header times
                # stay untouched. This measures replay latency, not live latency.
                writer.write('/vins/'+key, blob, start + time.monotonic_ns() - clock)
                counts[key] += 1
        return record

    for key, kind in OUTPUT.items():
        writer.create_topic(bag.TopicMetadata('/vins/'+key, type_name(kind), 'cdr'))
        node.create_subscription(kind, ns+'/'+key, callback(key), 200, raw=True)

    binary = Path(get_package_prefix('vins'))/'lib/vins/vins_node'
    cmd = [str(binary), str(args.output/'settings.yaml'), '--ros-args', '-r', '__ns:='+ns,
           '-p', 'rover_guard:=true', '-p', 'oak_rectified:=true', '-p',
           'rover_motion_recovery:='+str(not args.static_only).lower()]
    for key in INPUT:
        cmd.extend(['-r', key+':='+ns+key])
    with (args.output/'run.log').open('w') as log, (args.output/'memory.csv').open('w') as rss:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic()+10.
            while (not all(p.get_subscription_count() == 1 for p in pubs.values())
                   or not all(node.count_publishers(ns+'/'+k) == 1 for k in OUTPUT)):
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('VINS endpoints unavailable. See run.log')
                rclpy.spin_once(node, timeout_sec=.05)
            rss.write('elapsed_s,rss_kb,playback_lateness_ms\n')
            next_log = start
            worst_ms = 0.
            for ns_rx, topic, blob in stream(args.bag, meta, start, stop):
                if clock is None:
                    clock = time.monotonic_ns()
                if args.blackout and INPUT[topic] is Image:
                    msg = deserialize_message(blob, Image)
                    t = (msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec - origin)*1e-9
                    if args.blackout[0] <= t < args.blackout[1]:
                        # The Humble byte-sequence setter checks every pixel
                        # in Python. Fill the existing uint8 buffer in place.
                        memoryview(msg.data)[:] = bytes(len(msg.data))
                        blob = msg
                        counts['masked'+topic] += 1
                target = clock + ns_rx - start
                while (wait := target-time.monotonic_ns()) > 0:
                    rclpy.spin_once(node, timeout_sec=min(.05, wait*1e-9))
                    if proc.poll() is not None:
                        raise RuntimeError('VINS exited early. See run.log')
                elapsed = (ns_rx-origin)*1e-9
                check_deadline(args, target, elapsed, topic, 'before_publish')
                pubs[topic].publish(blob)
                counts[topic] += 1
                delay = check_deadline(args, target, elapsed, topic, 'after_publish')
                worst_ms = max(worst_ms, delay)
                if ns_rx >= next_log:
                    info = Path(f'/proc/{proc.pid}/status').read_text().splitlines()
                    kb = next(line.split()[1] for line in info if line.startswith('VmRSS:'))
                    rss.write(f'{(ns_rx-start)*1e-9:.3f},{kb},{delay:.3f}\n')
                    rss.flush()
                    next_log = ns_rx + 500_000_000
            counts['peak_input_lateness_ms'] = round(worst_ms, 3)
            deadline = time.monotonic() + 1.
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)
        finally:
            stop_node(proc)
    if proc.returncode or not all(counts[k] for k in (*INPUT, *OUTPUT)):
        raise RuntimeError(f'Incomplete replay {dict(counts)}. See run.log')
    if args.blackout and not all(counts['masked'+k] for k in INPUT if INPUT[k] is Image):
        raise RuntimeError('Blackout missed one or both image streams')
    return dict(counts)


def main():
    default = Path(get_package_share_directory('ugv_vins'))/'config'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', required=True, type=Path, help='New directory for results/')
    parser.add_argument('--config', type=Path, default=default)
    parser.add_argument('--domain', type=int, default=87, help='Isolated ROS domain, 1–101')
    parser.add_argument('--start', type=float, default=0.)
    parser.add_argument('--end', type=float)
    parser.add_argument('--max-lateness-ms', type=float, default=150.,
                        help='Abort when an input misses its original schedule by this much')
    parser.add_argument('--blackout', nargs=2, type=float, metavar=('FROM', 'TO'),
                        help='Zero both images during this sensor-time interval in bag seconds')
    parser.add_argument('--static-only', action='store_true', help='Disable moving reinitialization')
    args = parser.parse_args()
    if not math.isfinite(args.max_lateness_ms) or args.max_lateness_ms <= 0:
        parser.error('Expected a positive finite --max-lateness-ms')
    args.bag, args.output = args.bag.resolve(), args.output.resolve()
    meta = yaml.safe_load((args.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    types = {t['topic_metadata']['name']: t['topic_metadata']['type']
             for t in meta['topics_with_message_count'] if t['message_count']}
    if (meta['storage_identifier'] != 'sqlite3' or meta.get('compression_format')
            or any(types.get(k) != type_name(v) for k, v in INPUT.items())):
        parser.error('Expected an uncompressed SQLite bag with both rectified OAK images and IMU')
    origin = meta['starting_time']['nanoseconds_since_epoch']
    duration = meta['duration']['nanoseconds']
    end = duration*1e-9 if args.end is None else args.end
    if not 0 <= args.start < end <= duration*1e-9 or not 1 <= args.domain <= 101:
        parser.error('Check the interval and ROS domain')
    if args.blackout and not args.start <= args.blackout[0] < args.blackout[1] <= end:
        parser.error('Blackout must fall inside the replay interval')
    start = origin + round(args.start*1e9)
    stop = origin + (duration+1 if args.end is None else round(end*1e9))
    args.output.mkdir(parents=True, exist_ok=False)
    stage = args.output/'incomplete'
    stage.mkdir()
    for name in ('left.yaml', 'right.yaml'):
        shutil.copyfile(args.config/name, args.output/name)
    settings = (args.config/'vio.yaml').read_text()
    (args.output/'settings.yaml').write_text(settings.replace('@OUTPUT@', str(args.output)))
    (args.output/'parameters.json').write_text(json.dumps(vars(args), indent=2, default=str))
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    rclpy.init()
    node = rclpy.create_node('oak_replay_'+str(os.getpid()))
    writer = bag.SequentialWriter()
    try:
        writer.open(bag.StorageOptions(uri=str(stage/'results'), storage_id='sqlite3'),
                    bag.ConverterOptions('', ''))
        counts = replay(node, args, meta, origin, start, stop, writer)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        del writer
    # Keep incomplete runs out of the normal path used for downstream scoring.
    (args.output/'counts.json').write_text(json.dumps(counts, indent=2))
    (stage/'results').rename(args.output/'results')
    stage.rmdir()
    print(json.dumps(counts, indent=2))


if __name__ == '__main__':
    main()
