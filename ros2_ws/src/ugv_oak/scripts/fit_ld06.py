#!/usr/bin/env python3
"""Estimate the fixed RGB camera pose using the floor and static LD06 views."""

import argparse
import json
from pathlib import Path
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def project(view):
    """Back-project the median rectified depth into forward/left/up axes."""
    depth = view['depth'].astype(float) / 1000
    depth[depth == 0] = np.nan
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', 'All-NaN slice')
        z = np.nanmedian(depth, axis=0)
    z[np.isfinite(depth).sum(axis=0) < len(depth) / 3] = np.nan
    y, x = np.indices(z.shape)
    fx, _, cx, _, fy, cy, *_ = view['k']
    return np.stack([z, (cx - x) * z / fx, (cy - y) * z / fy], axis=-1)


def floor_pose(points, nominal_height):
    """Trim plane residuals iteratively, starting near the nominal floor."""
    p = points[int(0.64 * len(points)):].reshape(-1, 3)
    p = p[(p[:, 0] > 0.34) & (p[:, 0] < 1.15) &
          (abs(p[:, 2] + nominal_height) < 0.035)]
    for threshold in [0.025, 0.015, 0.008, 0.006, 0.005, 0.005]:
        if len(p) < 2000 or np.ptp(p[:, :2], axis=0).min() < 0.15:
            raise ValueError('Insufficient floor coverage')
        a = np.column_stack((p[:, :2], np.ones(len(p))))
        c = np.linalg.lstsq(a, p[:, 2], rcond=None)[0]
        residual = p[:, 2] - a @ c
        p = p[abs(residual) < threshold]
    height = -c[2] / np.linalg.norm([c[0], c[1], 1])
    roll = np.arctan(-c[1])
    pitch = np.arctan(c[0] * np.cos(roll))
    return np.array([height, roll, pitch]), float(np.std(residual))


def laser_lines(rays, yaw):
    """Combine repeated scans, then estimate normals on smooth short segments."""
    _, angle, ranges = rays.T
    angle = np.angle(np.exp(1j * (angle + yaw)))
    scan = []
    for b in np.arange(-0.76, 0.76, 0.008):
        use = abs(angle - b) < 0.004
        if use.sum() >= 4:
            a = np.median(angle[use])
            scan.append(np.array([np.cos(a), np.sin(a)]) * np.median(ranges[use]))
    scan = np.array(scan)
    normals, points = [], []
    for i in range(2, len(scan) - 2):
        segment = scan[i-2:i+3]
        if np.linalg.norm(segment - segment[2], axis=1).max() > 0.16:
            continue
        values, axes = np.linalg.eigh(np.cov(segment.T))
        if values[0] < values[1] * 0.12:
            normals.append(axes[:, 0])
            points.append(segment[2])
    if len(points) < 20:
        raise ValueError('No usable LD06 line segments')
    return cKDTree(points), np.array(normals)


def camera_slice(points, floor, lidar_height, band):
    height, roll, pitch = floor
    p = points @ Rotation.from_euler('xyz', [roll, pitch, 0]).as_matrix().T
    p[:, :, 2] += height
    samples = []
    for col in range(40, p.shape[1] - 40, 3):
        q = p[:, col:col+3].reshape(-1, 3)
        q = q[(abs(q[:, 2] - lidar_height) < band) &
              (q[:, 0] > 0.35) & (q[:, 0] < 3.3)]
        if len(q) >= 8:
            center = np.median(q[:, :2], axis=0)
            if np.median(abs(q[:, 0] - center[0])) < 0.015 + 0.008 * center[0]**2:
                samples.append(center)
    if len(samples) < 20:
        raise ValueError('Insufficient valid depth at laser height')
    return np.array(samples)


def transform(points, pose):
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


def matches(view, pose):
    points, tree, normals = view
    distance, idx = tree.query(transform(points, pose))
    return distance, tree.data[idx], normals[idx]


def solve(views, initial):
    """Robust point-to-line ICP with correspondences fixed during each solve."""
    pose = initial.copy()
    for _ in range(30):
        blocks = []
        for view in views:
            d, q, normal = matches(view, pose)
            good = d < 0.10
            blocks.append((view[0][good], q[good], normal[good]))
        if sum(len(b[0]) for b in blocks) < 25:
            raise ValueError('Insufficient overlap between LD06 and depth')

        def residual(x):
            return np.concatenate([np.sum((transform(p, x) - q) * n, axis=1)
                                   for p, q, n in blocks])

        fit = least_squares(residual, pose, loss='cauchy', f_scale=0.015,
                            bounds=(initial - [0.08, 0.08, 0.14],
                                    initial + [0.08, 0.08, 0.14]))
        delta = fit.x - pose
        pose = fit.x
        if np.linalg.norm(delta) < 1e-5:
            break
    return pose, float(np.linalg.cond(fit.jac))


def score(view, pose):
    """Count rejected correspondences at the full 100 mm cutoff."""
    d, q, normal = matches(view, pose)
    e = abs(np.sum((transform(view[0], pose) - q) * normal, axis=1))
    e[d >= 0.10] = 0.10
    return dict(samples=len(e), median_mm=float(np.median(e) * 1000),
                within_20mm=float(np.mean(e < 0.02)))


def origin(tree, name):
    joint = tree.find(f"./joint[@name='{name}']")
    if joint.get('type') != 'fixed':
        raise ValueError(f'{name} must be fixed')
    return np.fromstring(joint.find('origin').get('xyz'), sep=' '), np.fromstring(
        joint.find('origin').get('rpy'), sep=' ')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--band', type=float, default=0.02, help='slice half-width in metres')
    parser.add_argument('views', nargs='+', type=Path)
    args = parser.parse_args()
    tree = ET.parse(args.urdf)
    base, _ = origin(tree, 'base_joint')
    lidar, angles = origin(tree, 'base_lidar_link_joint')
    mount, rpy = origin(tree, '3d_camera_link_joint')
    if not np.allclose(angles[:2], 0):
        raise ValueError('Expected a horizontal laser')
    initial = np.r_[mount[:2] - lidar[:2], rpy[2]]
    floors, clouds, lines, stats = [], [], [], []
    for path in args.views:
        with np.load(path) as v:
            cloud = project(v)
            floor, rms = floor_pose(cloud, base[2] + mount[2])
            floors.append(floor)
            clouds.append(cloud)
            lines.append(laser_lines(v['rays'], angles[2]))
            stats.append(dict(file=str(path), height_roll_pitch=floor.tolist(), floor_std_m=rms))
    floor = np.median(floors, axis=0)
    views = [(camera_slice(p, floor, base[2] + lidar[2], args.band), *line)
             for p, line in zip(clouds, lines)]
    pose, condition = solve(views, initial)
    for i, (view, item) in enumerate(zip(views, stats)):
        item['nominal_xy_yaw'] = score(view, initial)
        item['fitted'] = score(view, pose)
        if len(views) > 1:
            other, _ = solve(views[:i] + views[i+1:], initial)
            item['held_out_xy_yaw'] = other.tolist()
            item['held_out_score'] = score(view, other)
    xyz = np.r_[pose[:2] + lidar[:2], floor[0] - base[2]]
    rpy = np.r_[floor[1:], pose[2]]
    print(json.dumps(dict(candidate_only=True, base_link_to_oak_xyz_m=xyz.tolist(),
                          rpy_rad=rpy.tolist(), rpy_deg=np.degrees(rpy).tolist(),
                          condition=condition, band_m=args.band, views=stats), indent=2))


if __name__ == '__main__':
    main()
