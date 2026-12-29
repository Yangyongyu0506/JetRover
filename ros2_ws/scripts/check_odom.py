#!/usr/bin/env python3
"""Check the public odometry, its source, TF ownership and scan coverage in a rover bag."""

import argparse
from math import hypot, isfinite
from pathlib import Path
import sys

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from ugv_localization.adaptive import messages, metadata
from ugv_localization.offline import xyz
from ugv_localization.stream import stamp_ns


STATIC = {'base_link': 'base_footprint', 'base_lidar_link': 'base_link'}
DYNAMIC = {'odom': 'map', 'base_footprint': 'odom'}


def insert(samples, msg, topic):
    t = stamp_ns(msg)
    if t <= 0 or (samples and t <= next(reversed(samples))):
        raise ValueError(f'{topic} duplicate or non-increasing stamp {t}')
    samples[t] = msg
    return t


def check(path, source):
    selected = '/odom/' + source
    topics = {selected: 'nav_msgs/msg/Odometry', '/odom': 'nav_msgs/msg/Odometry',
              '/tf': 'tf2_msgs/msg/TFMessage', '/tf_static': 'tf2_msgs/msg/TFMessage',
              '/scan': 'sensor_msgs/msg/LaserScan'}
    inputs, outputs, transforms, fixed = {}, {}, {}, {}
    scans, ages = [], []
    for topic, receipt, blob in messages(path, metadata(path), topics):
        if topic in ('/tf', '/tf_static'):
            for tf in deserialize_message(blob, TFMessage).transforms:
                child, parent = tf.child_frame_id, tf.header.frame_id
                if child in STATIC:
                    if (topic != '/tf_static' or parent != STATIC[child] or
                            (child in fixed and fixed[child] != tf.transform)):
                        raise ValueError(f'Conflicting static TF {parent} -> {child}')
                    fixed[child] = tf.transform
                if child in DYNAMIC:
                    if topic != '/tf' or parent != DYNAMIC[child]:
                        raise ValueError(f'Unexpected {topic} edge {parent} -> {child}')
                    if child == 'base_footprint':
                        insert(transforms, tf, topic)
        elif topic == '/scan':
            scan = deserialize_message(blob, LaserScan)
            if scan.header.frame_id != 'base_lidar_link':
                raise ValueError('Unexpected laser frame')
            scans.append(stamp_ns(scan))
        elif topic == selected:
            insert(inputs, deserialize_message(blob, Odometry), topic)
        else:
            msg = deserialize_message(blob, Odometry)
            t = insert(outputs, msg, topic)
            ages.append((receipt - t) * 1e-6)
            pose, twist = msg.pose.pose, msg.twist.twist
            q = xyz(pose.orientation) + [pose.orientation.w]
            values = xyz(pose.position) + q + xyz(twist.linear) + xyz(twist.angular)
            if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                    or not all(map(isfinite, values)) or abs(hypot(*q) - 1.) > .001):
                raise ValueError(f'Invalid public odometry at {t}')

    if (min(len(inputs), len(outputs), len(transforms), len(scans)) < 2
            or fixed.keys() != STATIC.keys()):
        raise ValueError(f'Need {selected}, /odom, /tf, /scan and fixed footprint-to-lidar TF')
    for t in inputs.keys() & outputs.keys():
        if inputs[t] != outputs[t]:
            raise ValueError(f'/odom differs from {selected} at {t}')
    for t in outputs.keys() & transforms.keys():
        pose, tf = outputs[t].pose.pose, transforms[t].transform
        if xyz(pose.position) != xyz(tf.translation) or pose.orientation != tf.rotation:
            raise ValueError(f'TF differs from /odom at {t}')

    common = len(inputs.keys() & outputs.keys() & transforms.keys())
    ratio = common / max(len(inputs), len(outputs), len(transforms))
    times = np.array(list(transforms))
    gaps = np.diff(times) * 1e-6
    scan_times = np.array(scans)
    coverage = np.mean((times[0] <= scan_times) & (scan_times <= times[-1]))
    p99 = np.percentile(ages, 99)
    print(f'{path.name} {source}={len(inputs)} /odom={len(outputs)} TF={len(transforms)} '
          f'matched={common} ({ratio:.2%}) scans_in_tf_range={coverage:.2%} '
          f'Hz={1000 / gaps.mean():.2f} max_gap_ms={max(gaps):.1f} age_p99_ms={p99:.2f}')
    return ratio >= .99 and coverage >= .99 and max(gaps) < 250 and min(ages) >= -50 and p99 <= 250


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=('raw', 'fused'), default='raw')
    parser.add_argument('bags', nargs='+', type=Path)
    args = parser.parse_args()
    ok = True
    for bag in args.bags:
        try:
            ok &= check(bag, args.source)
        except (KeyError, TypeError, ValueError, OSError) as exc:
            print(f'{bag}: {exc}', file=sys.stderr)
            ok = False
    raise SystemExit(0 if ok else 1)
