#!/usr/bin/env python3
"""Fit horizontal camera pose to LD06 returns on multiple static chessboard planes."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from fit_ld06 import origin

OPTICAL_TO_FLU = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def select_poses(paths):
    selected, poses = [], []
    for path in paths:
        with np.load(path) as data:
            if data['rmse'] > 0.5:
                continue
            rot = cv2.Rodrigues(data['r'])[0]
            c = rot @ data['obj'].mean(axis=0) + data['t'].ravel()
            if any(np.linalg.norm(c-x) < 0.035 and np.linalg.norm(rot[:, 2]-n) < 0.12
                   for x, n in poses):
                continue
            selected.append(path)
            poses.append((c, rot[:, 2]))
    return selected


def fit_focal(paths):
    """Only estimate focal scale. Preserve aspect, principal point and distortion."""
    objects, pixels = [], []
    for path in paths:
        with np.load(path) as data:
            objects.append(data['obj'])
            pixels.append(data['corners'])
            k, d = data['k'], data['d']
    if len(objects) < 3:
        raise ValueError('Need at least three different poses')
    flags = (cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_FIX_PRINCIPAL_POINT |
             cv2.CALIB_FIX_TANGENT_DIST | cv2.CALIB_RATIONAL_MODEL |
             cv2.CALIB_USE_INTRINSIC_GUESS)
    for i in range(1, 7):
        flags |= getattr(cv2, f'CALIB_FIX_K{i}')
    rms, k, _, _, _, sd, _, errors = cv2.calibrateCameraExtended(
        objects, pixels, (640, 360), k, d, flags=flags)
    return dict(k=k.tolist(), rms_px=rms, fy_std_px=float(sd.ravel()[1]),
                per_pose_rms_px=errors.ravel().tolist(), files=[p.name for p in paths])


def extract(path, laser, laser_yaw, mount, floor, k):
    data = np.load(path)
    if data['rmse'] > 0.5:
        return None
    obj, d = data['obj'], data['d']
    ok, rv, tv = cv2.solvePnP(obj, data['corners'], k, d)
    if not ok:
        return None
    rot = cv2.Rodrigues(rv)[0]
    # Apply the tilt measured with the floor before estimating yaw.
    align = Rotation.from_euler('xyz', [*floor[1:], 0]).as_matrix() @ OPTICAL_TO_FLU
    center = align @ (rot @ obj.mean(axis=0) + tv.ravel())
    normal = align @ rot[:, 2]
    if normal[0] < 0:
        normal *= -1
    j, a, r = data['rays'].T
    xy = np.column_stack([np.cos(a + laser_yaw), np.sin(a + laser_yaw)]) * r[:, None]
    xy += laser[:2]
    rel = xy - (center[:2] + mount[:2])
    along = rel @ np.array([-normal[1], normal[0]])
    mask = (abs(along) < 0.10) & (abs(rel @ normal[:2]) < 0.075)
    points = xy[mask]
    if len(points) < 35 or np.ptp(along[mask]) < 0.13 or abs(normal[2]) > 0.25:
        return None
    # Suppress stray edge returns, requiring coverage across the board.
    for limit in [0.012, 0.007]:
        _, vec = np.linalg.eigh(np.cov(points.T))
        axis = vec[:, 0]
        err = (points - points.mean(axis=0)) @ axis
        points = points[abs(err) < limit]
        if len(points) < 30:
            return None
    agreement = abs(axis @ normal[:2]) / np.linalg.norm(normal[:2])
    if np.ptp(points @ vec[:, 1]) < 0.12 or agreement < 0.97:
        return None
    return center, normal, points, path.name


def error(pose, sample, height_difference):
    center, norm, points, _ = sample
    rot = Rotation.from_euler('z', pose[2]).as_matrix()
    delta = points - ((rot @ center)[:2] + pose[:2])
    return delta @ (rot @ norm)[:2] + (height_difference - center[2]) * norm[2]


def solve(samples, initial, dz):
    # Equal contribution per board location, regardless of scan density.
    def residual(pose):
        return np.concatenate([error(pose, s, dz) * np.sqrt(250 / len(s[2]))
                               for s in samples])
    return least_squares(residual, initial, loss='soft_l1', f_scale=0.004,
                         bounds=(initial - [0.08, 0.08, 0.15], initial + [0.08, 0.08, 0.15]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rgb-yaml', type=Path, help='Export tentative RGB CameraInfo')
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--floor-fit', type=Path, required=True)
    parser.add_argument('files', nargs='+', type=Path)
    args = parser.parse_args()
    tree = ET.parse(args.urdf)
    lidar, angles = origin(tree, 'base_lidar_link_joint')
    nominal, rpy = origin(tree, '3d_camera_link_joint')
    fit = json.loads(args.floor_fit.read_text())
    floor = [fit['base_link_to_oak_xyz_m'][2], *fit['rpy_rad'][:2]]
    dz = lidar[2] - floor[0]
    initial = np.r_[nominal[:2], rpy[2]]
    paths = select_poses(args.files)
    focal = fit_focal(paths)
    k = np.array(focal['k'])
    if args.rgb_yaml:
        with np.load(paths[0]) as first:
            distortion = first['d'].ravel().tolist()
        projection = np.column_stack((k, np.zeros(3)))
        matrices = [('camera_matrix', 3, 3, k.ravel().tolist()),
                    ('distortion_coefficients', 1, len(distortion), distortion),
                    ('rectification_matrix', 3, 3, np.eye(3).ravel().tolist()),
                    ('projection_matrix', 3, 4, projection.ravel().tolist())]
        lines = ['image_width: 640', 'image_height: 360', 'camera_name: /rgb',
                 'distortion_model: rational_polynomial']
        for name, rows, cols, values in matrices:
            lines.extend([f'{name}:', f'  rows: {rows}', f'  cols: {cols}',
                          f'  data: {values}'])
        args.rgb_yaml.write_text('\n'.join(lines) + '\n')
    samples = []
    for path in paths:
        s = extract(path, lidar, angles[2], nominal, floor, k)
        if s is None:
            continue
        samples.append(s)
    if len(paths) < 4 or len(samples) < 3 or np.ptp([s[1][1] for s in samples]) < 0.35:
        print(json.dumps(dict(candidate_only=True, focal=focal,
                              plane_count=len(samples), status='insufficient yaw diversity'),
                         indent=2))
        return
    solution = solve(samples, initial, dz)
    out = []
    for i, s in enumerate(samples):
        # Withhold this pose from both the focal fit and plane registration.
        remaining = [p for p in paths if p.name != s[3]]
        fo = fit_focal(remaining)
        held_k = np.array(fo['k'])
        training = [extract(p, lidar, angles[2], nominal, floor, held_k) for p in remaining]
        training = [a for a in training if a is not None]
        other = solve(training, initial, dz).x
        test = extract(next(p for p in paths if p.name == s[3]),
                       lidar, angles[2], nominal, floor, held_k)
        item = dict(file=s[3], points=len(s[2]), normal=s[1].tolist(),
                    held_out_fx=held_k[0, 0], held_out_xy_yaw=other.tolist())
        for name, x in [('nominal', initial), ('fit', solution.x), ('held_out', other)]:
            sample = test if name == 'held_out' else s
            item[name + '_rms_mm'] = (float(np.sqrt(np.mean(error(x, sample, dz)**2))*1000)
                                      if sample is not None else None)
        out.append(item)
    print(json.dumps(dict(candidate_only=True, focal=focal,
                          base_link_to_oak_xyz_m=[*solution.x[:2], floor[0]],
                          rpy_rad=[*floor[1:], solution.x[2]],
                          condition=float(np.linalg.cond(solution.jac)), samples=out), indent=2))


if __name__ == '__main__':
    main()
