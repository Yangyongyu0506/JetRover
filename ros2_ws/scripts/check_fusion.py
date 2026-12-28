#!/usr/bin/env python3
"""Audit a shadow-fusion SQLite bag without publishing anything to the ROS graph."""

import argparse
from collections import Counter
import json
from math import hypot, isfinite
from pathlib import Path
import sys

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from ugv_localization.adaptive import messages, metadata
from ugv_localization.offline import FRAMES, xyz
from ugv_localization.stream import stamp_ns


RAW, FUSED, STATUS = '/odom/raw', '/odom/fused', '/odom/fusion_status'


def check(path):
    topics = {RAW: 'nav_msgs/msg/Odometry', FUSED: 'nav_msgs/msg/Odometry',
              STATUS: 'std_msgs/msg/String'}
    data = {RAW: {}, FUSED: {}}
    ages = []
    reports = []
    for topic, receipt, blob in messages(path, metadata(path), topics):
        if topic == STATUS:
            info = json.loads(deserialize_message(blob, String).data)
            for key in ('laser', 'vins'):
                gain = info[key]['gain']
                if (len(gain) != 3 or not all(0 <= x <= 1 for x in gain)
                        or not 0 <= info[key]['quality'] <= 1
                        or (info[key]['reason'] != 'update' and any(gain))):
                    raise ValueError(f'Invalid {key} diagnostic at {receipt}')
            # rosbag play --delay may rewind /clock just before the first
            # input. Only compare counters of an initialized trajectory.
            if info['base']['outputs'] > 0:
                reports.append(info)
            continue
        msg = deserialize_message(blob, Odometry)
        stamp = stamp_ns(msg)
        if data[topic] and stamp <= next(reversed(data[topic])):
            raise ValueError(f'{topic} duplicate or decreasing stamp {stamp}')
        twist = xyz(msg.twist.twist.linear) + xyz(msg.twist.twist.angular)
        data[topic][stamp] = twist
        if topic == FUSED:
            pose = msg.pose.pose
            q = xyz(pose.orientation)+[pose.orientation.w]
            if ((msg.header.frame_id, msg.child_frame_id) != FRAMES['base']
                    or not all(map(isfinite, xyz(pose.position)+q+twist))
                    or abs(hypot(*q)-1.) > .001):
                raise ValueError(f'Invalid fused output at {stamp}')
            ages.append((receipt-stamp)*1e-6)

    raw, fused = data[RAW], data[FUSED]
    if min(len(raw), len(fused), len(reports)) < 2:
        raise ValueError('Need /odom/raw, /odom/fused and /odom/fusion_status in the recording')
    shared = raw.keys() & fused.keys()
    if any(raw[t] != fused[t] for t in shared):
        raise ValueError('Fused twist differs from chassis feedback')
    ratio = len(shared)/max(len(raw), len(fused))
    gap = np.diff(list(fused))*1e-6
    p50, p99, worst = np.percentile(ages, [50, 99, 100])
    print(f'{path.name} raw={len(raw)} fused={len(fused)} matched={len(shared)} '
          f'({ratio:.2%}) Hz={1000/gap.mean():.2f} max_gap_ms={max(gap):.1f} '
          f'age_ms(p50/p99/max)={p50:.2f}/{p99:.2f}/{worst:.2f}')
    start, end = reports[0], reports[-1]
    for source in ('laser', 'vins'):
        reasons = Counter(r[source]['reason'] for r in reports)
        updates = end[source]['updates'] - start[source]['updates']
        print(f'  {source} updates={updates} status_samples={dict(reasons)}')
    print('  chassis', {k: end['base'][k]-start['base'][k]
                         for k in ('outputs', 'rejected', 'discontinuities')})
    return (ratio >= .99 and min(ages) >= -50 and p99 <= 250
            and end['clock_resets'] == start['clock_resets']
            and end['base']['outputs'] > start['base']['outputs'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', nargs='+', type=Path)
    args = parser.parse_args()
    ok = True
    for bag in args.bags:
        try:
            ok &= check(bag)
        except (KeyError, TypeError, ValueError, OSError) as exc:
            print(f'{bag}: {exc}', file=sys.stderr)
            ok = False
    raise SystemExit(0 if ok else 1)
