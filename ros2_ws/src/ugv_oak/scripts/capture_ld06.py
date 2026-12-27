#!/usr/bin/env python3
"""Capture one stationary view of aligned depth and LD06 scans for offline fitting."""

import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node('capture_ld06')
    depth, scans, info = [], [], []
    node.create_subscription(Image, '/oak/stereo/image_raw', depth.append, qos)
    node.create_subscription(CameraInfo, '/oak/stereo/camera_info', info.append, qos)
    node.create_subscription(LaserScan, '/scan', scans.append, qos)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and (len(depth) < 32 or len(scans) < 25):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if len(scans) < 15 or len(depth) < 20 or not info:
        raise SystemExit(f'Insufficient messages: {len(scans)} scans, {len(depth)} depth')
    if any(s.header.frame_id != 'base_lidar_link' for s in scans):
        raise SystemExit('Unexpected LiDAR frame')
    if any(m.encoding != '16UC1' or m.header.frame_id != 'oak_rgb_camera_optical_frame'
           for m in depth) or info[0].header.frame_id != depth[0].header.frame_id:
        raise SystemExit('Expected RGB-aligned metric depth')

    def stamps(messages):
        return np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in messages])

    td, ts = stamps(depth), stamps(scans)
    # Variable scan sizes. Keep the actual azimuth and scan index for each ray.
    rays = []
    for j, s in enumerate(scans):
        r = np.asarray(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        valid = np.isfinite(r) & (r > max(0.15, s.range_min)) & (r < s.range_max)
        rays.append(np.stack([np.full(valid.sum(), j), a[valid], r[valid]], axis=1))
    images = [np.frombuffer(m.data, '<u2').reshape(m.height, m.step // 2)[:, :m.width]
              for m in depth]
    if min(td[-1], ts[-1]) - max(td[0], ts[0]) < 1.0:
        raise SystemExit('Scans and depth do not overlap')
    out = Path(os.environ.get('UGV_DATA_DIR', Path.home() / '.ros' / 'jetrover')) / 'oak_calibration' / time.strftime('view-%Y%m%d-%H%M%S.npz')
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, depth=images, k=info[0].k, rays=np.concatenate(rays),
                        depth_time=td, scan_time=ts)
    print(out, len(images), 'depth frames,', len(scans), 'scans')


if __name__ == '__main__':
    main()
