#!/usr/bin/env python3
"""Measure OAK stream health and rectification without changing calibration."""

import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CameraInfo, Image


def residuals(left, right):
    """Return absolute vertical disparities from mutual descriptor matches."""
    orb = cv2.ORB_create(nfeatures=1200, fastThreshold=10)
    kl, dl = orb.detectAndCompute(left, None)
    kr, dr = orb.detectAndCompute(right, None)
    if dl is None or dr is None:
        return []
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(dl, dr)
    errors = []
    for m in matches:
        x, y = kl[m.queryIdx].pt
        u, v = kr[m.trainIdx].pt
        if m.distance < 38 and 0 < x - u < 96:
            errors.append(abs(y - v))
    return errors


def board_residuals(left, right):
    """Match indexed corners on the rover's 11x8 board, avoiding repeated ORB features."""
    points = []
    for image in (left, right):
        ok, corners = cv2.findChessboardCornersSB(
            image, (11, 8), flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            return []
        if corners[0, 0, 0] > corners[-1, 0, 0]:
            corners = corners[::-1]
        points.append(corners[:, 0, 1])
    return abs(points[0] - points[1]).tolist()


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    node = rclpy.create_node('check_oak')
    streams = {'rgb': 'image_raw', 'stereo': 'image_raw',
               'left': 'image_rect', 'right': 'image_rect'}
    frames = {k: {} for k in streams}
    info = {}

    def receive(msg, key):
        stamp = msg.header.stamp
        ns = stamp.sec * 1000000000 + stamp.nanosec
        if len(frames[key]) < 45:
            frames[key][ns] = msg

    for key, topic in streams.items():
        node.create_subscription(Image, f'/oak/{key}/{topic}',
                                 lambda msg, k=key: receive(msg, k), qos)
        node.create_subscription(CameraInfo, f'/oak/{key}/camera_info',
                                 lambda msg, k=key: info.update({k: msg}), qos)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if min(map(len, frames.values())) >= 40 and len(info) == 4:
            break
    node.destroy_node()
    rclpy.shutdown()

    report = {}
    for key, seq in frames.items():
        if len(seq) < 10 or key not in info:
            raise SystemExit(f'Missing camera info or insufficient frames for {key}')
        msg, cam = next(iter(seq.values())), info[key]
        if (msg.width, msg.height, msg.header.frame_id) != (
                cam.width, cam.height, cam.header.frame_id) or min(cam.k[0], cam.k[4]) <= 0:
            raise SystemExit(f'Invalid CameraInfo for {key}')
        report[key] = dict(size=[msg.width, msg.height], encoding=msg.encoding,
                           frame=msg.header.frame_id, frames=len(seq),
                           hz=round((len(seq) - 1) * 1e9 / (max(seq) - min(seq)), 2),
                           k=cam.k.tolist(), d=cam.d.tolist(), p=cam.p.tolist())

    depth = frames['stereo'].values()
    if report['stereo']['encoding'] != '16UC1':
        raise SystemExit('Expected millimetre depth images')
    if (report['rgb']['frame'], report['rgb']['size']) != (
            report['stereo']['frame'], report['stereo']['size']):
        raise SystemExit('Depth is not in the RGB frame')
    report['nonzero_depth_fraction'] = float(np.mean([
        np.count_nonzero(np.frombuffer(m.data, np.uint16)) / (m.width * m.height)
        for m in depth]))

    def mono(msg):
        if msg.encoding != 'mono8':
            raise SystemExit('Expected mono8 stereo pair')
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]

    errors, offsets, indexed = [], [], []
    for t, left in list(frames['left'].items())[::3]:
        u = min(frames['right'], key=lambda stamp: abs(t - stamp))
        if abs(t - u) <= 3000000:
            offsets.append(abs(t - u) / 1e6)
            a, b = mono(left), mono(frames['right'][u])
            indexed.extend(board_residuals(a, b))
            errors.extend(residuals(a, b))
    if len(indexed) >= 3 * 88:
        errors = indexed
        report['method'] = '11x8 checkerboard'
    else:
        report['method'] = 'ORB (sensitive to repeated patterns)'
    report['pairs'] = len(offsets)
    report['max_skew_ms'] = max(offsets, default=None)
    report['matches'] = len(errors)
    if len(errors) >= 30:
        report['vertical_error_px_median_p90'] = np.percentile(errors, [50, 90]).tolist()
    target = Path(os.environ.get('UGV_DATA_DIR', Path.home() / '.ros' / 'jetrover')) / 'oak_calibration' / time.strftime('%Y%m%d-%H%M%S')
    target.mkdir(parents=True)
    (target / 'check.json').write_text(json.dumps(report, indent=2))
    print(target)
    for key in streams:
        print(key, {k: v for k, v in report[key].items() if k not in ['k', 'd', 'p']})
    print({k: v for k, v in report.items() if k not in streams})
    if not report['nonzero_depth_fraction'] or len(errors) < 30 or len(offsets) < 3:
        raise SystemExit('Inconclusive stereo check. Check timing, lighting and texture.')


if __name__ == '__main__':
    main()
