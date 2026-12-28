#!/usr/bin/env python3
"""Estimate the time to ADD to RF2O stamps to match chassis heading changes.

Read raw ROS 2 SQLite3 messages only. No node, TF publication or motor control.
The result includes both clocks' processing delays. It is not a USB latency.
"""

import argparse
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
import yaml


GRID_MS = np.arange(-200, 201)
BASE = '/odom/raw'
LASER = '/odom/laser'
SCAN = '/scan'


def read_bag(folder):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan

    info = yaml.safe_load((folder/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info['storage_identifier'] != 'sqlite3' or info.get('compression_format'):
        raise ValueError('Expected an uncompressed rosbag2 SQLite3 bag')
    rows = {BASE: [], LASER: [], SCAN: []}
    origin = int(info['starting_time']['nanoseconds_since_epoch'])
    for part in info['relative_file_paths']:
        db = sqlite3.connect((folder/part).resolve().as_uri()+'?mode=ro', uri=True)
        try:
            for number, topic, kind in db.execute('SELECT id,name,type FROM topics'):
                if topic not in rows:
                    continue
                expected = 'sensor_msgs/msg/LaserScan' if topic == SCAN else 'nav_msgs/msg/Odometry'
                if kind != expected:
                    raise ValueError('Unexpected message type on '+topic)
                query = 'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id'
                for rx, blob in db.execute(query, (number,)):
                    m = deserialize_message(blob, LaserScan if topic == SCAN else Odometry)
                    t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
                    if topic == SCAN:
                        if (m.header.frame_id != 'base_lidar_link' or m.angle_increment == 0
                                or len(m.ranges) < 64 or not math.isfinite(m.angle_increment)
                                or not 0. < m.time_increment < .01):
                            raise ValueError('Invalid LD06 scan or frame')
                        extra = (m.angle_increment, (len(m.ranges)-1)*m.time_increment)
                    else:
                        frame = 'odom' if topic == BASE else 'laser_odom'
                        q = m.pose.pose.orientation
                        if (m.header.frame_id != frame or m.child_frame_id != 'base_footprint'
                                or not abs(math.hypot(q.x, q.y, q.z, q.w)-1) < .01):
                            raise ValueError('Invalid frame or rotation on '+topic)
                        extra = (math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),)
                    rows[topic].append(((t-origin)*1e-9, (rx-t)*1e-6, *extra))
        finally:
            db.close()
    for topic, raw in rows.items():
        a = np.asarray(raw)
        if len(a) < 3:
            raise ValueError('Too few samples on '+topic)
        if not np.all(np.isfinite(a)) or np.any(np.diff(a[:, 0]) <= 0):
            raise ValueError('Nonfinite or nonmonotonic '+topic)
        if topic != SCAN:
            a[:, 2] = np.unwrap(a[:, 2])
        rows[topic] = a
    return rows


def intervals(bt, yaw, lt, angle, matched):
    """Use one constant set of intervals across every candidate shift."""
    if (not np.all(np.isfinite(bt)) or not np.all(np.isfinite(yaw))
            or np.any(np.diff(bt) <= 0)):
        raise ValueError('Invalid chassis series')
    start, end = lt[:-1], lt[1:]
    d = np.diff(angle)
    keep = (matched[:-1] & matched[1:] & (end-start > .065) & (end-start < .15)
            & (start > bt[0]+.2) & (end < bt[-1]-.2) & (np.abs(d) < .22))
    for k in np.flatnonzero((np.diff(bt) > .060) | (np.abs(np.diff(yaw)) > .17)):
        keep &= (start-.2 >= bt[k+1]) | (end+.2 <= bt[k])
    return start[keep], end[keep], d[keep], keep


def errors(bt, yaw, start, end, delta, shifts=GRID_MS):
    """Compare integrated angles over actual intervals, without RF2O twist smoothing."""
    result = []
    for ms in shifts:
        x = np.interp(start+ms*.001, bt, yaw)
        y = np.interp(end+ms*.001, bt, yaw)
        result.append(np.rad2deg(delta-(y-x)))
    return np.asarray(result)


def fit(bt, yaw, start, end, delta):
    """Select by changes of base yaw rate and score with a smooth robust loss."""
    if len(delta) < 30:
        raise ValueError('Too few valid RF2O intervals')
    err = errors(bt, yaw, start, end, delta)
    # Excitation comes entirely from the independent base reference. Constant
    # yaw rate alone does not constrain a time offset.
    rates = (delta-np.deg2rad(err[::50]))/(end-start)
    excited = np.ptp(rates, axis=0) > .12
    if excited.sum() < 20:
        raise ValueError('Too few turn transitions. Alternate turning and stopping.')
    loss = np.sqrt(1+(err[:, excited]/.3)**2)-1.
    cost = loss.mean(axis=1)
    best = int(np.argmin(cost))
    groups = np.floor((start[excited]-start[0])/2.).astype(int)
    blocks = np.column_stack([loss[:, groups == i].sum(axis=1) for i in np.unique(groups)])
    rng = np.random.default_rng(730)
    n = blocks.shape[1]
    weights = rng.multinomial(n, np.full(n, 1/n), size=500)
    estimates = GRID_MS[np.argmin(blocks @ weights.T, axis=0)]
    low, high = np.percentile(estimates, [2.5, 97.5])
    warnings = []
    if n < 6:
        warnings.append('Fewer than six two-second blocks containing turn transitions')
    if high-low > 30 or low <= GRID_MS[0]+5 or high >= GRID_MS[-1]-5:
        warnings.append('Weak timing constraint or optimum near the search boundary')
    if not (np.min(rates) < -.15 and np.max(rates) > .15):
        warnings.append('Include both left and right turns')
    return dict(offset_ms=int(GRID_MS[best]), intervals=int(len(start)),
                excited=int(excited.sum()), blocks=n, block_range_ms=[float(low), float(high)],
                mae_deg=float(np.mean(np.abs(err[best]))),
                excited_mae_deg=float(np.mean(np.abs(err[best, excited]))),
                warnings=warnings), excited


def observation(data):
    """Construct intervals within a single bag before any pooling."""
    b, l, s = (data[k] for k in (BASE, LASER, SCAN))
    matched = np.isin(l[:, 0], s[:, 0])
    start, end, delta, _ = intervals(b[:, 0], b[:, 2], l[:, 0], l[:, 2], matched)
    return (b[:, 0], b[:, 2], start, end, delta), matched


def evaluate(values, reference_ms):
    if not math.isfinite(reference_ms) or abs(reference_ms) > 200:
        raise ValueError('Reference offset outside +/-200 ms')
    stats, active = fit(*values)
    prior = errors(*values, shifts=[reference_ms])[0]
    stats.update(reference_ms=reference_ms, reference_mae_deg=float(np.mean(abs(prior))),
                 reference_excited_mae_deg=float(np.mean(abs(prior[active]))))
    return stats


def combine(recordings, reference_ms=None):
    """Pool first-ray intervals. Never interpolate or bootstrap across bag boundaries."""
    if len(recordings) < 2:
        raise ValueError('At least two first-ray recordings are required')
    parts = []
    next_start = 0.
    for data in recordings:
        if not np.all(data[SCAN][:, 2] < 0):
            raise ValueError('Only first-ray recordings can be combined')
        (bt, yaw, start, end, delta), _ = observation(data)
        if len(delta) < 30:
            raise ValueError('Too few valid RF2O intervals in one recording')
        # Each candidate has a 200 ms margin inside its own reference series.
        # An extra gap keeps adjacent recordings in separate two-second blocks.
        shift = next_start - bt[0]
        parts.append((bt+shift, yaw, start+shift, end+shift, delta))
        next_start = bt[-1]+shift+4.
    values = tuple(np.concatenate(x) for x in zip(*parts))
    stats = evaluate(values, 80. if reference_ms is None else reference_ms)
    stats.update(clock='first_ray', recordings=len(parts))
    return stats


def analyze(data, reference_ms=None):
    l, s = data[LASER], data[SCAN]
    signed = np.sign(s[:, 2])
    if not np.all(signed == signed[0]):
        raise ValueError('Mixed scan clocks in one bag')
    new = signed[0] < 0
    if reference_ms is None:
        reference_ms = 80. if new else -75.
    values, matched = observation(data)
    stats = evaluate(values, reference_ms)
    if matched.mean() < .98:
        stats['warnings'].append('Less than 98% of RF2O poses matched a recorded scan')
    if not new:
        stats['warnings'].append('Legacy publication clock. Do not transfer to first-ray scans.')
    dt = np.diff(s[:, 0])*1000
    stats.update(clock='first_ray' if new else 'publication',
                 scans=len(s), odometry=len(l), matched=int(matched.sum()),
                 scan_interval_ms=np.percentile(dt, [50, 99, 100]).tolist(),
                 scan_gaps_over_150ms=int(sum(dt > 150)),
                 scan_age_ms=np.percentile(s[:, 1], [50, 99]).tolist(),
                 odom_age_ms=np.percentile(l[:, 1], [50, 99]).tolist())
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path, nargs='+')
    parser.add_argument('--reference-ms', type=float)
    parser.add_argument('--combine', action='store_true',
                        help='Also pool intervals if all first-ray recordings pass individually')
    args = parser.parse_args()
    if args.combine and (len(args.bags) < 2 or
                         len({p.resolve() for p in args.bags}) != len(args.bags)):
        parser.error('--combine requires two or more distinct bag directories')
    recordings = []
    ok = True
    for bag in args.bags:
        try:
            data = read_bag(bag)
            result = analyze(data, args.reference_ms)
            if args.combine:
                recordings.append(data)
            ok &= not result['warnings']
        except (ValueError, OSError, sqlite3.Error) as exc:
            result = {'error': str(exc)}
            ok = False
        print(json.dumps(dict(bag=bag.name, **result), allow_nan=False), flush=True)
    if args.combine and ok:
        result = combine(recordings, args.reference_ms)
        print(json.dumps(dict(bag='combined', **result), allow_nan=False))
        ok = not result['warnings']
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
