#!/usr/bin/env python3
"""Compare VINS outputs on the original sensor clock, without launching ROS nodes."""

import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3

import numpy as np
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from std_msgs.msg import String


def messages(folder, topic, kind):
    meta = yaml.safe_load((folder / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier'] != 'sqlite3' or meta.get('compression_format'):
        raise ValueError('Expected an uncompressed rosbag2 SQLite3 directory')
    for filename in meta['relative_file_paths']:
        db = sqlite3.connect((folder / filename).resolve().as_uri() + '?mode=ro', uri=True)
        try:
            query = ('SELECT data FROM messages WHERE topic_id IN '
                     '(SELECT id FROM topics WHERE name=?) ORDER BY id')
            for blob, in db.execute(query, (topic,)):
                yield deserialize_message(blob, kind)
        finally:
            db.close()


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def review(folder, clock, moving, td, max_age, offset):
    health = [json.loads(m.data) for m in messages(folder, '/vins/health', String)]
    poses = []
    for m in messages(folder, '/vins/odometry', Odometry):
        v = m.twist.twist.linear
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if not (np.isfinite([p.x, p.y, p.z]).all()
                and abs(np.linalg.norm([q.x, q.y, q.z, q.w]) - 1.) < .01):
            raise ValueError(f'{folder} invalid pose at {stamp(m)}')
        poses.append((stamp(m), np.linalg.norm([v.x, v.y, v.z])))
    if not health or len(poses) < 2:
        raise ValueError(f'{folder} lacks VINS health or odometry')
    # The optimizer reports health in IMU time and the pose in image time.
    timed = [m for m in health if m['stamp'] > 0]
    t = np.array([m['stamp'] - td + offset for m in timed])
    tracking = np.array([m['state'] == 'tracking' for m in timed])
    p, speed = np.array(poses).T
    p += offset
    if not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) < 0):
        raise ValueError(f'{folder} has invalid health timestamps')
    if (not np.isfinite(p).all() or not np.isfinite(speed).all()
            or speed.max() > 2 or np.any(np.diff(p) <= 0)):
        raise ValueError(f'{folder} has invalid VINS speeds or non-monotonic timestamps')
    if p[0] < clock[0]-1 or p[-1] > clock[-1]+1:
        raise ValueError(f'{folder} does not use the original recording clock')
    # No interpolation. Both a validated state and a matching published pose
    # must be available. A later waiting/reset status immediately removes credit.
    i = np.searchsorted(t, clock, side='right') - 1
    j = np.searchsorted(p, clock, side='right') - 1
    usable = ((i >= 0) & (j >= 0) & tracking[i] & (abs(t[i]-p[j]) <= .002)
              & (clock-p[j] <= max_age))
    gaps = np.flatnonzero(np.diff(p) > .5)
    return dict(bag=str(folder), poses=len(p), peak_speed_m_s=float(speed.max()),
                resets=dict(Counter(m['reason'] for m in health if m['state'] == 'reset')),
                health_without_time=len(health)-len(timed),
                first_pose_s=float(p[0]-clock[0]), last_pose_s=float(p[-1]-clock[0]),
                max_gap_s=float(np.diff(p).max()), moving_valid=int((moving & usable).sum()),
                moving_fraction=float(usable[moving].mean()) if moving.any() else None,
                gaps_over_half_second=[dict(start_s=float(p[k]-clock[0]),
                                            duration_s=float(p[k+1]-p[k])) for k in gaps])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original', type=Path)
    parser.add_argument('replays', type=Path, nargs='+')
    parser.add_argument('--replays-only', action='store_true',
                        help='Use just the chassis clock of an older bag without VINS health')
    parser.add_argument('--start', type=float, default=0., help='First scored bag second')
    parser.add_argument('--end', type=float, help='Exclusive end of the scored interval')
    parser.add_argument('--td', type=float, default=-.010633226, help='IMU time minus image time (s)')
    parser.add_argument('--offset-ms', type=float, default=15., help='Optimized pose offset (ms)')
    parser.add_argument('--max-age', type=float, default=.160, help='Pose validity window (s)')
    args = parser.parse_args()
    if not np.isfinite([args.td, args.offset_ms]).all() or not 0 < args.max_age <= 1:
        parser.error('Expected finite td and a validity window of at most one second')
    raw = [(stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z)
           for m in messages(args.original, '/odom/raw', Odometry)]
    if len(raw) < 2 or not np.isfinite(raw).all():
        parser.error('Missing or invalid chassis series')
    clock, vx, wz = np.array(raw).T
    if np.any(np.diff(clock) <= 0):
        parser.error('Non-monotonic chassis timestamps')
    meta = yaml.safe_load((args.original/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    origin = meta['starting_time']['nanoseconds_since_epoch']*1e-9
    end = args.end if args.end is not None else meta['duration']['nanoseconds']*1e-9 + 1.
    if not np.isfinite([args.start, end]).all() or not 0 <= args.start < end:
        parser.error('Invalid time interval')
    moving = (((abs(vx) > .03) | (abs(wz) > .1))
              & (clock >= origin+args.start) & (clock < origin+end))
    bags = args.replays if args.replays_only else [args.original, *args.replays]
    results = [review(folder, clock, moving, args.td, args.max_age, args.offset_ms / 1000.)
               for folder in bags]
    print(json.dumps(dict(time_basis='sensor', moving_samples=int(moving.sum()),
                          first_chassis_s=float(clock[0]-origin),
                          moving_interval_s=[args.start, args.end],
                          max_age_s=args.max_age, td_s=args.td, offset_ms=args.offset_ms,
                          results=results),
                     indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
