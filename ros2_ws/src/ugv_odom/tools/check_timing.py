#!/usr/bin/env python3
"""Check the rover's uncompressed rosbag2 SQLite timestamps without starting ROS."""

import argparse
from pathlib import Path
import sqlite3
import struct

import numpy as np
import yaml


RAW = ('/odom/raw', '/odom/laser', '/vins/odometry', '/vins/imu_propagate')
ALIGNED = tuple('/odom/aligned/' + k for k in ('base', 'laser', 'vins'))


def read(path):
    meta = yaml.safe_load((path / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier'] != 'sqlite3' or meta.get('compression_format'):
        raise ValueError('Expected an uncompressed SQLite3 bag')
    data = {topic: [] for topic in RAW + ALIGNED}
    signs = set()
    for filename in meta['relative_file_paths']:
        db = sqlite3.connect((path / filename).resolve().as_uri() + '?mode=ro', uri=True)
        try:
            for i, name, kind in db.execute('SELECT id,name,type FROM topics'):
                if name == '/scan' and kind == 'sensor_msgs/msg/LaserScan':
                    # Same little-endian CDR as below. Skip the padded frame ID.
                    for (raw,) in db.execute(
                            'SELECT substr(data,1,128) FROM messages WHERE topic_id=?', (i,)):
                        if raw[:2] != b'\x00\x01':
                            raise ValueError('Expected little-endian CDR')
                        size, = struct.unpack_from('<I', raw, 12)
                        if raw[16:16+size] == b'base_lidar_link\x00':
                            start = 16 + ((size+3)//4)*4
                            increment, = struct.unpack_from('<f', raw, start+8)
                            signs.add(increment < 0)
                    continue
                if name not in data:
                    continue
                if kind != 'nav_msgs/msg/Odometry':
                    raise ValueError('Unexpected type for ' + name)
                # CDR encapsulation followed by Header.stamp. Do not read image payloads.
                query = ('SELECT timestamp,substr(data,1,12) FROM messages '
                         'WHERE topic_id=? ORDER BY id')
                for arrival, header in db.execute(query, (i,)):
                    if header[:2] != b'\x00\x01':
                        raise ValueError('Expected little-endian CDR')
                    sec, nsec = struct.unpack_from('<iI', header, 4)
                    data[name].append((arrival, sec*10**9+nsec))
        finally:
            db.close()
    if len(signs) > 1:
        raise ValueError("Mixed LD06 scan clock conventions in one recording")
    data["first_ray"] = True in signs
    return data


def check(data, max_age_ms, require_aligned, laser_offset_ms=None):
    if laser_offset_ms is None:
        laser_offset_ms = 80. if data.get("first_ray") else -75.
    ok = True
    topics = RAW
    if require_aligned or any(data[k] for k in ALIGNED):
        topics += ALIGNED
    print('topic                      samples  arrival_Hz   age_ms(p50/p99/max)  gap_ms')
    for topic in topics:
        if len(data[topic]) < 2:
            print(topic, 'missing or insufficient data')
            ok = False
            continue
        arrival, t = np.asarray(data[topic], dtype=np.int64).T
        age = (arrival-t)*1e-6
        gap = np.diff(t)*1e-6
        hz = (len(t)-1)*1e9/max(1, int(arrival[-1]-arrival[0]))
        print(f'{topic:26} {len(t):7d} {hz:10.2f}   ',
              np.percentile(age, [50, 99, 100]).round(1), f'{gap.max():8.1f}')
        if min(gap) <= 0 or min(age) < -50 or np.percentile(age, 99) > max_age_ms:
            ok = False
    if ALIGNED[0] in topics:
        print(f'Expected laser correction {laser_offset_ms:+g} ms')
        sets = [{t for _, t in data[k]} for k in ALIGNED]
        matched = set.intersection(*sets)
        laser = {t + round(laser_offset_ms*1e6) for _, t in data['/odom/laser']}
        covered = len(matched & laser)
        ratio = covered / max(1, len(laser))
        print(f'Exact triples {len(matched)}. Matched recorded laser stamps '
              f'{covered}/{len(laser)} ({ratio:.1%})')
        ok &= ratio >= .95
    return ok


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--max-age-ms', type=float, default=250.)
    parser.add_argument('--laser-offset-ms', type=float,
                        help='Override automatic selection from the LD06 scan order')
    parser.add_argument('--require-aligned', action='store_true')
    args = parser.parse_args()
    ok = check(read(args.bag), args.max_age_ms, args.require_aligned, args.laser_offset_ms)
    raise SystemExit(0 if ok else 1)
