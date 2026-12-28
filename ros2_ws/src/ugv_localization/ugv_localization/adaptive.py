"""Replay a SQLite3 bag in receipt order. No ROS graph, playback or actuators."""

import argparse
from collections import Counter
from heapq import merge
import csv
import json
from math import isfinite
from pathlib import Path
import sqlite3
import sys

import yaml

from .offline import FRAMES, TOPICS, clock_config, scan_profiles
from .stream import EXTRINSICS, HEALTH, SCAN, MotionStream
# Keep earlier standalone bag analyses importing these helpers working.
from .stream import Associations as Associations, pose_values as pose_values


def messages(path, meta, topics):
    """Merge SQLite fragments in bag file order, with stable ties per fragment."""
    last = -1
    for filename in meta['relative_file_paths']:
        db = sqlite3.connect((path/filename).resolve().as_uri()+'?mode=ro', uri=True)
        try:
            names = {}
            for i, name, kind in db.execute('SELECT id,name,type FROM topics'):
                if name in topics:
                    if kind != topics[name]:
                        raise ValueError(f'{name} has unexpected type {kind}')
                    names[i] = name
            if not names:
                continue
            query = ('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ('
                     + ','.join('?' for _ in names) + ') ORDER BY timestamp,id')
            for i, receipt, blob in db.execute(query, tuple(names)):
                if receipt < last:
                    raise ValueError('Overlapping bag fragments or receipt clock reset')
                last = receipt
                yield names[i], receipt, blob
        finally:
            db.close()


def metadata(path):
    meta = yaml.safe_load((path/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier'] != 'sqlite3' or meta.get('compression_format'):
        raise ValueError('Expected an uncompressed sqlite3 bag')
    return meta


def replay_time(frame_ns, receipt_ns, latest, origin, duration, delay_ms):
    """Use a mapped replay time or a simulated delay, preserving arrival order."""
    if not origin-10**9 <= frame_ns <= origin+duration+10**9:
        raise ValueError('Recomputed stamps do not belong to the original bag')
    if delay_ms is not None:
        return max(latest, frame_ns + round(delay_ms*1e6))
    if not origin-10**9 <= receipt_ns <= origin+duration+10**9:
        raise ValueError('Receipts are outside the original bag clock, specify an assumed delay')
    return receipt_ns


def recomputed(path, topics, td, delay_ms, origin, duration):
    """Merge only VINS poses and status from a second replay of the same input."""
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message as decode
    from std_msgs.msg import String

    if delay_ms is not None and not (isfinite(delay_ms) and delay_ms >= 0):
        raise ValueError('The assumed replay delay must be finite and nonnegative')
    meta = metadata(path)
    if not set(topics).issubset(row['topic_metadata']['name']
                                for row in meta['topics_with_message_count']):
        raise ValueError('Recomputed bag must contain both VINS odometry and health')
    latest = 0
    for topic, receipt, blob in messages(path, meta, topics):
        if topic == HEALTH:
            frame_ns = round((json.loads(decode(blob, String).data)['stamp']-td)*1e9)
        else:
            stamp = decode(blob, Odometry).header.stamp
            frame_ns = stamp.sec*10**9 + stamp.nanosec
        latest = replay_time(frame_ns, receipt, latest, origin, duration, delay_ms)
        yield topic, latest, blob


def write_csv(path, rows):
    keys = dict.fromkeys(key for row in rows for key in row)
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, list(keys))
        writer.writeheader()
        writer.writerows(rows)


def analyze(path, output, cfg, rectified, settings, replacement=None, delay_ms=None):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message as decode
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    meta = metadata(path)
    cfg = clock_config(cfg, scan_profiles(path, meta))
    origin = int(meta['starting_time']['nanoseconds_since_epoch'])
    declared = {row['topic_metadata']['name'] for row in meta['topics_with_message_count']}
    topics = {k: 'nav_msgs/msg/Odometry' for k in TOPICS}
    topics.update({SCAN: 'sensor_msgs/msg/LaserScan', HEALTH: 'std_msgs/msg/String',
                   EXTRINSICS: 'tf2_msgs/msg/TFMessage'})
    replay = MotionStream(cfg, rectified, settings, origin, has_scan=SCAN in declared,
                          has_health=HEALTH in declared or replacement is not None)
    output.mkdir(parents=True, exist_ok=False)
    types = {SCAN: LaserScan, HEALTH: String, EXTRINSICS: TFMessage}
    trajectory = []
    counts = Counter()
    if replacement is None:
        stream = messages(path, meta, topics)
    else:
        subset = {name: topics.pop(name) for name in (HEALTH, '/vins/odometry')}
        alternate = recomputed(replacement, subset, replay.td, delay_ms, origin,
                               meta['duration']['nanoseconds'])
        stream = merge(messages(path, meta, topics), alternate, key=lambda record: record[1])
    for topic, ns, blob in stream:
        counts[topic] += 1
        row = replay.feed(topic, decode(blob, types.get(topic, Odometry)), ns)
        if row is not None:
            trajectory.append(row)
    if not trajectory:
        raise ValueError('No usable base poses')
    for src, pending in replay.pending.items():
        replay.fusion.reject(src, (ns-origin)*1e-9, pending.stamp, 'missing_quality')
    updates = replay.fusion.updates
    write_csv(output/'trajectory.csv', trajectory)
    write_csv(output/'updates.csv', updates)
    extrinsic = replay.extrinsic
    diag = dict(bag=path.name, origin_ns=origin, config=cfg, counts=counts, td=replay.td,
                auxiliary_quality=replay.enabled, base_outputs=len(trajectory),
                recomputed_bag=str(replacement) if replacement else None,
                mapped_replay_receipts=replacement is not None and delay_ms is None,
                assumed_delay_ms=delay_ms,
                vins_body_T_base_footprint=extrinsic.tolist() if extrinsic is not None else None,
                decisions={src: Counter(r['reason'] for r in updates if r['source'] == src)
                           for src in FRAMES})
    (output/'diagnostics.json').write_text(json.dumps(diag, indent=2, allow_nan=False)+'\n')
    return diag


def main():
    from ament_index_python.packages import get_package_share_directory

    def config(pkg):
        return Path(get_package_share_directory(pkg))/'config'

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--rectified', type=Path)
    parser.add_argument('--settings', type=Path, default=config('ugv_vins')/'vio.yaml')
    parser.add_argument('--recomputed-vins', type=Path,
                        help='Replace recorded VINS with a replay bag')
    timing = parser.add_mutually_exclusive_group()
    timing.add_argument('--assumed-delay-ms', type=float, help='Explicit synthetic VINS delay')
    timing.add_argument('--replay-receipts', action='store_true',
                        help='Use replay_vins.py receipts mapped to the original clock')
    args = parser.parse_args()
    timed = args.replay_receipts or args.assumed_delay_ms is not None
    if ((args.recomputed_vins is not None) != timed
            or (args.recomputed_vins and len(args.bags) != 1)):
        parser.error('Use --recomputed-vins with --assumed-delay-ms or --replay-receipts on one bag')
    cfg_path = args.config or config('ugv_localization')/'adaptive.yaml'
    cfg = yaml.safe_load(cfg_path.read_text())
    rectified = args.rectified or config('ugv_oak')/cfg['camera']/'rectified.json'
    failed = False
    for bag in args.bags:
        try:
            diag = analyze(bag, args.output/bag.resolve().name, cfg, rectified, args.settings,
                           args.recomputed_vins, args.assumed_delay_ms)
            print(bag.name, diag['base_outputs'], diag['decisions'], flush=True)
        except Exception as exc:
            print(f'Failed {bag}: {exc}', file=sys.stderr, flush=True)
            failed = True
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
