"""Replay a SQLite3 bag in receipt order. No ROS graph, playback or actuators."""

import argparse
from collections import Counter
from heapq import merge
import csv
import json
from math import atan2, hypot, isfinite
from pathlib import Path
import re
import sqlite3
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .incremental import Fusion, Observation
from .offline import FRAMES, TOPICS, body_to_footprint, clock_config, scan_profiles, transform, xyz
from .quality import Scan, visual_score


HEALTH = '/vins/health'
SCAN = '/scan'
EXTRINSICS = '/tf_static'


class Associations:
    """Match each auxiliary pose to its own quality, independent of callback order."""

    def __init__(self, cfg, has_scan, has_health):
        self.fusion = Fusion(cfg)
        self.enabled = dict(laser=has_scan, vins=has_health)
        self.pending = {}
        self.metrics = {}
        self.epoch = None
        self.last_health = -float('inf')

    def invalidate(self, source, receipt, stamp, reason, epoch=None):
        self.metrics.pop(source, None)
        self.pending.pop(source, None)
        self.fusion.reject(source, receipt, stamp, reason, epoch)

    def _match(self, source):
        pose = self.pending.get(source)
        info = self.metrics.get(source)
        if pose is None or info is None or abs(pose.stamp-info.stamp) > .002:
            return
        # Never make a correction visible before both messages arrived.
        pose.receipt = max(pose.receipt, info.receipt)
        pose.quality, pose.epoch = info.quality, info.epoch
        pose.scan, pose.details = info.scan, info.details
        self.fusion.observe(source, pose)
        self.pending.pop(source)
        self.metrics.pop(source)

    def expire(self, now):
        for source, pose in list(self.pending.items()):
            if now-pose.receipt > .025:
                self.pending.pop(source)
                self.fusion.reject(source, now, pose.stamp, 'missing_quality')

    def pose(self, source, sample):
        if not self.enabled[source]:
            sample.quality = self.fusion.cfg['unobserved_score']
            self.fusion.observe(source, sample)
            return
        old = self.pending.get(source)
        if old is not None:
            self.fusion.reject(source, sample.receipt, old.stamp, 'missing_quality')
        self.pending[source] = sample
        self._match(source)

    def health(self, receipt, stamp, info):
        epoch = int(info['epoch'])
        state = info['state']
        if (not isfinite(stamp) or epoch < 0 or stamp < self.last_health
                or not -.02 <= receipt-stamp < self.fusion.cfg['age_s'][1]):
            self.invalidate('vins', receipt, stamp, 'invalid_health', epoch)
            return
        self.last_health = stamp
        if self.epoch != epoch:
            # Lower epochs with later stamps can follow a node restart.
            self.fusion.clear('vins')
            self.metrics.pop('vins', None)
            self.epoch = epoch
        if state != 'tracking':
            self.invalidate('vins', receipt, stamp, state+'_'+str(info['reason']), epoch)
            return
        q = visual_score(info, self.fusion.cfg['vins'])
        details = {name: info[name] for name in ('tracked', 'stereo', 'rejected',
                                                 'mean_reprojection_px', 'gyro_bias', 'acc_bias')}
        if 'current_inliers' in info:
            details['current_inliers'] = info['current_inliers']
        self.metrics['vins'] = Observation(stamp, receipt, (), q, epoch, details=details)
        self._match('vins')

    def scan(self, receipt, stamp, cloud):
        if not -.02 <= receipt-stamp < self.fusion.cfg['age_s'][1]:
            self.invalidate('laser', receipt, stamp, 'stale_scan')
            return
        q = cloud.score(self.fusion.cfg['laser'])
        details = dict(valid_fraction=cloud.valid_fraction,
                       occupied_fraction=cloud.occupied_fraction,
                       front_valid_fraction=cloud.front_valid_fraction,
                       visibility_q=cloud.visibility_score(self.fusion.cfg['laser']),
                       min_eigenvalue=cloud.min_eigenvalue,
                       front_near_fraction=cloud.front_near_fraction,
                       near_span_deg=cloud.near_span_deg, near_median_m=cloud.near_median_m,
                       near_q=cloud.obstruction_score(self.fusion.cfg['laser']))
        self.metrics['laser'] = Observation(stamp, receipt, (), q, scan=cloud, details=details)
        self._match('laser')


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


def pose_values(msg, extrinsic):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    rot = xyz(q) + [q.w]
    if not all(map(isfinite, xyz(p)+rot)) or abs(hypot(*rot)-1) > .01:
        raise ValueError('Invalid pose')
    R = Rotation.from_quat(rot).as_matrix()
    pt = R @ extrinsic[:3, 3] + xyz(p)
    R = R @ extrinsic[:3, :3]
    return pt[0], pt[1], atan2(R[1, 0], R[0, 0])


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
    replay = Associations(cfg, SCAN in declared, HEALTH in declared or replacement is not None)
    offset = {k: v*.001 for k, v in cfg['offset_ms'].items()}
    # Health uses IMU time, optimized odometry uses image time.
    td = 0.
    if replay.enabled['vins']:
        td = float(re.search(r'^td:\s*([^\s#]+)', settings.read_text(), re.M)[1])
    output.mkdir(parents=True, exist_ok=False)
    edges, trajectory = {}, []
    extrinsic, lidar = None, None
    identity = np.eye(4)
    counts = Counter()
    if replacement is None:
        stream = messages(path, meta, topics)
    else:
        subset = {name: topics.pop(name) for name in (HEALTH, '/vins/odometry')}
        alternate = recomputed(replacement, subset, td, delay_ms, origin,
                               meta['duration']['nanoseconds'])
        stream = merge(messages(path, meta, topics), alternate, key=lambda record: record[1])
    for topic, ns, blob in stream:
        counts[topic] += 1
        receipt = (ns-origin)*1e-9
        replay.expire(receipt)
        if topic == EXTRINSICS:
            for tf in decode(blob, TFMessage).transforms:
                key = tf.header.frame_id, tf.child_frame_id
                q = tf.transform.rotation
                edges[key] = transform(Rotation.from_quat(xyz(q)+[q.w]).as_matrix(),
                                       xyz(tf.transform.translation))
            if ('base_footprint', 'base_link') in edges:
                if ('base_link', 'base_lidar_link') in edges:
                    lidar = (edges['base_footprint', 'base_link']
                             @ edges['base_link', 'base_lidar_link'])
                if ('base_link', '3d_camera_link') in edges:
                    extrinsic = body_to_footprint(edges, rectified, settings)
            continue
        if topic == HEALTH:
            try:
                info = json.loads(decode(blob, String).data)
                stamp = (round(info['stamp']*1e9)-origin)*1e-9 - td + offset['vins']
                replay.health(receipt, stamp, info)
            except (ValueError, TypeError, KeyError, OverflowError):
                replay.invalidate('vins', receipt, receipt, 'invalid_health')
            continue
        msg = decode(blob, LaserScan if topic == SCAN else Odometry)
        raw = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        source = 'laser' if topic == SCAN else TOPICS[topic]
        stamp = (raw-origin)*1e-9 + offset[source]
        if topic == SCAN:
            if msg.header.frame_id == 'base_lidar_link' and lidar is not None:
                replay.scan(receipt, stamp, Scan.from_ranges(
                    msg.ranges, msg.angle_min, msg.angle_increment,
                    msg.range_min, msg.range_max, lidar, cfg['laser']['near_limit_m']))
            continue
        if (msg.header.frame_id, msg.child_frame_id) != FRAMES[source]:
            replay.invalidate(source, receipt, stamp, 'wrong_frame')
            continue
        if source == 'vins':
            speed = hypot(*xyz(msg.twist.twist.linear))
            if extrinsic is None:
                replay.invalidate(source, receipt, stamp, 'missing_extrinsics')
                continue
            if not isfinite(speed) or speed > cfg['max_speed_m_s']:
                replay.invalidate(source, receipt, stamp, 'invalid_speed')
                continue
        try:
            pose = pose_values(msg, extrinsic if source == 'vins' else identity)
        except ValueError:
            replay.invalidate(source, receipt, stamp, 'invalid_pose')
            continue
        sample = Observation(stamp, receipt, pose)
        if source == 'base':
            row = replay.fusion.base(sample)
            if row is not None:
                trajectory.append(dict(stamp_ns=raw, **row))
        else:
            replay.pose(source, sample)
    if not trajectory:
        raise ValueError('No usable base poses')
    for src, pending in replay.pending.items():
        replay.fusion.reject(src, receipt, pending.stamp, 'missing_quality')
    updates = replay.fusion.updates
    write_csv(output/'trajectory.csv', trajectory)
    write_csv(output/'updates.csv', updates)
    diag = dict(bag=path.name, origin_ns=origin, config=cfg, counts=counts, td=td,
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
