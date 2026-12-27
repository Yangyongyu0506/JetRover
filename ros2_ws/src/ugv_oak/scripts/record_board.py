#!/usr/bin/env python3
"""Record static chessboard corners and simultaneous scans. No EEPROM writes."""

import argparse
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def detect(msg, size):
    data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    bgr = data[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, size, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    corners = corners.reshape(-1, 2)
    if corners[0, 0] > corners[-1, 0]:
        corners = corners[::-1].copy()
    return corners


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=5)
    parser.add_argument('--size', default='11x8')
    parser.add_argument('--square', type=float, default=0.02)
    args = parser.parse_args()
    size = tuple(map(int, args.size.split('x')))
    obj = np.zeros((size[0] * size[1], 3), np.float32)
    obj[:, :2] = np.mgrid[:size[0], :size[1]].T.reshape(-1, 2) * args.square
    cv2.setNumThreads(2)
    rclpy.init()
    n = rclpy.create_node('record_chessboard')
    frames, scans, info = [], [], []
    n.create_subscription(Image, '/oak/rgb/image_raw', frames.append, qos)
    n.create_subscription(CameraInfo, '/oak/rgb/camera_info', info.append, qos)
    n.create_subscription(LaserScan, '/scan', scans.append, qos)
    folder = Path(os.environ.get('UGV_DATA_DIR', Path.home() / '.ros' / 'jetrover')) / 'oak_calibration' / 'board'
    folder.mkdir(parents=True, exist_ok=True)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        frames.clear()
        scans.clear()
        start = time.monotonic()
        while time.monotonic() - start < 1.4:
            rclpy.spin_once(n, timeout_sec=0.1)
        if len(frames) < 8 or len(scans) < 6 or not info:
            print('waiting', len(frames), len(scans), flush=True)
            continue
        a, b = detect(frames[2], size), detect(frames[-1], size)
        if a is None or b is None or np.max(np.linalg.norm(a-b, axis=1)) > 2.0:
            print('no stable board', flush=True)
            continue
        k, d = info[-1].k.reshape(3, 3), np.asarray(info[-1].d)
        corners = (a+b) / 2
        ok, r, t = cv2.solvePnP(obj, corners, k, d)
        if not ok:
            continue
        pred = cv2.projectPoints(obj, r, t, k, d)[0].reshape(-1, 2)
        rmse = np.sqrt(np.mean(np.sum((corners - pred)**2, axis=1)))
        center = cv2.Rodrigues(r)[0] @ obj.mean(axis=0) + t.ravel()
        rays = []
        for j, scan in enumerate(scans[2:]):
            distance = np.asarray(scan.ranges)
            theta = scan.angle_min + np.arange(len(distance)) * scan.angle_increment
            use = np.isfinite(distance) & (distance > 0.12) & (distance < 3)
            rays.append(np.stack([np.full(use.sum(), j), theta[use], distance[use]], axis=1))
        target = folder / time.strftime('board-%Y%m%d-%H%M%S.npz')
        np.savez_compressed(target, k=k, d=d, obj=obj, corners=corners, r=r, t=t,
                            rays=np.concatenate(rays), rmse=rmse)
        print(target.name, np.round(center, 3), 'rms', round(float(rmse), 3), flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
