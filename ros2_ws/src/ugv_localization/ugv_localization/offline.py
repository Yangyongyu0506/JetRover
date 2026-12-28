"""Read only the selected odometry and calibration messages. No ROS graph is created."""

import argparse
import csv
import json
from pathlib import Path
import re
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .filter import increments, relative, run


TOPICS = {'/odom/raw': 'base', '/odom/laser': 'laser', '/vins/odometry': 'vins'}
FRAMES = {'base': ('odom', 'base_footprint'), 'laser': ('laser_odom', 'base_footprint'),
          'vins': ('vins_world', 'vins_body')}


def xyz(v):
    return [v.x, v.y, v.z]


def transform(rotation, translation):
    a = np.eye(4)
    a[:3, :3] = rotation
    a[:3, 3] = translation
    return a


def camera_transforms(rectified, settings):
    """Read fixed OAK transforms once, outside sensor callbacks."""
    rig = json.loads(rectified.read_text())['rect_left_to_rgb']
    block = settings.read_text().split('body_T_cam0:', 1)[1].split('body_T_cam1:', 1)[0]
    data = json.loads(re.search(r'data:\s*(\[.*?\])', block, re.S)[1])
    imu_left = np.array(data, dtype=float).reshape(4, 4)
    rgb_left = transform(rig['R'], rig['T_m'])
    for matrix in (imu_left, rgb_left):
        r = matrix[:3, :3]
        if (not np.isfinite(matrix).all() or not np.allclose(matrix[3], [0., 0., 0., 1.])
                or not np.allclose(r.T @ r, np.eye(3), atol=.001) or np.linalg.det(r) <= 0.):
            raise ValueError('Invalid OAK rigid transform')
    optical = transform([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], [0, 0, 0])
    return imu_left, optical, rgb_left


def body_to_footprint(edges, rectified, settings):
    return mounted_camera(edges, camera_transforms(rectified, settings))


def mounted_camera(edges, calibration):
    """Return T_vins_body_base_footprint using mounting TF and OAK calibration."""
    imu_left, optical, rgb_left = calibration
    base_left = (edges['base_footprint', 'base_link'] @ edges['base_link', '3d_camera_link']
                 @ optical @ rgb_left)
    return imu_left @ np.linalg.inv(base_left)


def scan_profiles(path, meta):
    """Detect this rover's scan convention without inspecting motion or fitting it."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan

    profiles = set()
    for filename in meta['relative_file_paths']:
        db = sqlite3.connect((path/filename).resolve().as_uri() + '?mode=ro', uri=True)
        try:
            query = ('SELECT data FROM messages WHERE topic_id IN '
                     "(SELECT id FROM topics WHERE name='/scan' AND type='sensor_msgs/msg/LaserScan')")
            for blob, in db.execute(query):
                m = deserialize_message(blob, LaserScan)
                if m.header.frame_id == 'base_lidar_link':
                    profiles.add('first_ray' if m.angle_increment < 0 else 'publication')
        finally:
            db.close()
    if len(profiles) > 1:
        raise ValueError('Mixed LD06 scan clocks in one recording')
    return next(iter(profiles), 'unobserved')


def clock_config(cfg, profile):
    """Choose per bag, keeping the input config unchanged across batch runs."""
    offsets = cfg['offset_ms'].copy()
    if profile == 'first_ray' and 'first_ray_laser_ms' in cfg:
        offsets['laser'] = cfg['first_ray_laser_ms']
    return dict(cfg, offset_ms=offsets, laser_header=profile)


def read_bag(path):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    meta = yaml.safe_load((path / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier'] != 'sqlite3' or meta.get('compression_format'):
        raise ValueError('Expected an uncompressed ROS 2 sqlite3 bag')
    origin = int(meta['starting_time']['nanoseconds_since_epoch'])
    rows = {s: [] for s in TOPICS.values()}
    counts = {s: dict(invalid=0, wrong_frame=0, non_increasing=0) for s in rows}
    counts['laser']['scan_profile'] = scan_profiles(path, meta)
    edges = {}
    query = """SELECT t.name,t.type,m.data FROM messages m JOIN topics t ON m.topic_id=t.id
               WHERE t.name IN (?,?,?,?) ORDER BY m.id"""
    for filename in meta['relative_file_paths']:
        db = sqlite3.connect((path / filename).resolve().as_uri() + '?mode=ro', uri=True)
        try:
            for topic, kind, blob in db.execute(query, (*TOPICS, '/tf_static')):
                if topic == '/tf_static':
                    for tf in deserialize_message(blob, TFMessage).transforms:
                        key = (tf.header.frame_id, tf.child_frame_id)
                        r = tf.transform.rotation
                        edges[key] = transform(Rotation.from_quat(xyz(r) + [r.w]).as_matrix(),
                                               xyz(tf.transform.translation))
                    continue
                src = TOPICS[topic]
                if kind != 'nav_msgs/msg/Odometry':
                    raise ValueError(f'{topic} has unexpected type {kind}')
                msg = deserialize_message(blob, Odometry)
                if (msg.header.frame_id, msg.child_frame_id) != FRAMES[src]:
                    counts[src]['wrong_frame'] += 1
                    continue
                stamp = msg.header.stamp
                ns = int(stamp.sec)*10**9 + int(stamp.nanosec)
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                values = xyz(p) + xyz(q) + [q.w]
                if not np.isfinite(values).all() or abs(np.linalg.norm(values[3:])-1.) > .01:
                    counts[src]['invalid'] += 1
                    continue
                if rows[src] and rows[src][-1][0] >= ns:
                    counts[src]['non_increasing'] += 1
                    continue
                rows[src].append((ns, values))
        finally:
            db.close()
    return origin, rows, edges, counts


def poses(samples, extrinsic):
    a = np.array([p for _, p in samples])
    rot = Rotation.from_quat(a[:, 3:]).as_matrix()
    pos = a[:, :3] + rot @ extrinsic[:3, 3]
    rot = rot @ extrinsic[:3, :3]
    return np.column_stack((pos[:, :2], np.arctan2(rot[:, 1, 0], rot[:, 0, 0])))


def analyze(path, out, cfg, rectified, settings):
    origin, rows, edges, counts = read_bag(path)
    cfg = clock_config(cfg, counts['laser'].get('scan_profile', 'unobserved'))
    out.mkdir(parents=True, exist_ok=False)
    diag = dict(bag=path.name, origin_ns=origin, config=cfg, sources=counts)
    try:
        events, stamps, track = {}, {}, {}
        for src, samples in rows.items():
            stat = counts[src]
            stat['samples'] = len(samples)
            if len(samples) < 2:
                continue
            extrinsic = np.eye(4)
            if src == 'vins':
                extrinsic = body_to_footprint(edges, rectified, settings)
                diag['vins_body_T_base_footprint'] = extrinsic.tolist()
            ns = np.array([t for t, _ in samples], dtype=np.int64)
            ns += round(cfg['offset_ms'][src]*1e6)
            stamps[src] = ns
            t = (ns-origin)*1e-9
            stat.update(first_s=float(t[0]), last_s=float(t[-1]))
            track[src] = poses(samples, extrinsic)
            events[src] = increments(t, track[src], src, cfg, stat)
        missing = [s for s in rows if not events.get(s)]
        if missing:
            raise ValueError(f'No usable observations for {missing}')
        start = max(s['first_s'] for s in counts.values())
        end = min(s['last_s'] for s in counts.values())
        diag.update(common_start_s=start, common_end_s=end)
        if end <= start:
            raise ValueError('No overlap across odometry streams')
        ns = stamps['base']
        t = (ns-origin)*1e-9
        base = relative(track['base'])
        both = events['base'] + events['laser']
        dual = run(t, both, cfg)
        triple = run(t, both + events['vins'], cfg)
        data = np.column_stack((base, dual, triple))
        if not np.isfinite(data).all():
            raise ValueError('Non-finite trajectory')
        with (out / 'trajectory.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['stamp_ns', 'time_s'] + [k+'_'+field for k in ('base', 'dual', 'triple')
                                                 for field in ('x', 'y', 'yaw')])
            for i, row in enumerate(data):
                w.writerow([int(ns[i]), f'{t[i]:.9f}', *row])
    except Exception as exc:
        diag['error'] = str(exc)
        raise
    finally:
        (out / 'diagnostics.json').write_text(json.dumps(diag, indent=2, allow_nan=False)+'\n')


def main():
    from ament_index_python.packages import get_package_share_directory
    def config(pkg):
        return Path(get_package_share_directory(pkg)) / 'config'

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=config('ugv_localization')/'offline.yaml')
    parser.add_argument('--rectified', type=Path)
    parser.add_argument('--settings', type=Path, default=config('ugv_vins')/'vio.yaml')
    parser.add_argument('--no-offsets', action='store_true')
    parser.add_argument('--base-yaw-only', action='store_true',
                        help='Use only linear velocities from RF2O and VINS')
    args = parser.parse_args()
    cfg = yaml.safe_load(args.config.read_text())
    cfg['base_yaw_only'] = args.base_yaw_only
    if args.no_offsets:
        cfg['offset_ms'] = dict.fromkeys(TOPICS.values(), 0)
        cfg.pop('first_ray_laser_ms', None)
    rectified = args.rectified or config('ugv_oak') / cfg['camera'] / 'rectified.json'
    failed = False
    for bag in args.bags:
        target = args.output / bag.resolve().name
        try:
            analyze(bag, target, cfg, rectified, args.settings)
            print(f'{bag.name} -> {target}', flush=True)
        except Exception as exc:
            print(f'Failed {bag}: {exc}', flush=True)
            failed = True
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
