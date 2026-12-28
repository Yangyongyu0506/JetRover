#!/usr/bin/env python3
"""Run deterministic synthetic motion through the rover fusion callbacks."""

import argparse
import csv
from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'src' / 'ugv_localization'
sys.path.insert(0, str(PACKAGE))
from ugv_localization.incremental import MODES, Observation
from ugv_localization.quality import Scan
from ugv_localization.stream import Associations


COVER = ('joint_cover', 'missing_front')
CASES = ('nominal', 'corridor', 'moving_objects', *COVER, 'weak_vision',
         'unflagged_vision', 'wheel_slip', 'blackout', 'epoch', 'stale')
DT = .02
TIME = np.arange(1201) * DT
FAULT = (TIME >= 8.) & (TIME < 16.)
BEAMS = np.arange(360) * np.pi / 180


def path(v, w):
    """Simulate one SE(2) trajectory with velocity sampled at interval midpoints."""
    heading = np.cumsum(w) * DT
    direction = heading - .5 * w * DT
    return np.column_stack((np.cumsum(v * np.cos(direction)) * DT,
                            np.cumsum(v * np.sin(direction)) * DT, heading))


def scan(pose, case, index):
    """Raycast walls of a room, a corridor or alternating near-field obstacles."""
    x, y, yaw = pose
    c, s = np.cos(BEAMS + yaw), np.sin(BEAMS + yaw)
    with np.errstate(divide='ignore'):
        dx = (np.where(c >= 0, 6., -3.) - x) / c
        dy = (np.where(s >= 0, 4., -3.) - y) / s
    if case == 'corridor':
        ranges = dy
    else:
        ranges = np.minimum(dx, dy)
    if case == 'moving_objects':
        ranges[:260] = .8 + .45 * (index % 2)
    if case in COVER:
        # The stationary field test showed a broad 9 cm foreground return.
        # Exercise this geometry while moving as a separate synthetic test.
        ranges[np.cos(BEAMS) >= .5] = .09 if case == 'joint_cover' else np.inf
    return Scan.from_ranges(ranges, 0., np.pi / 180, .02, 25., np.eye(4))


def samples(case, seed):
    """Produce asynchronous observations after conversion to the common body frame."""
    rng = np.random.default_rng(seed)
    moving = (TIME > 1.) & (TIME < 23.)
    v = moving * (.17 + .035 * np.cos(TIME * 1.2))
    w = moving * (.32 * np.sin(.63 * TIME))
    truth = path(v, w)
    scale = 1.045 + rng.normal(0., .008)
    wheel = path(v * (scale + (.4 * FAULT if case == 'wheel_slip' else 0.)),
                 w * 1.009 + moving * rng.normal(.0007, .0005))
    events = [(t + .001, 'base', t, pose) for t, pose in zip(TIME, wheel)]
    for src, stride, delay in [('laser', 5, .089), ('vins', 4, .119)]:
        damaged = (case in ('corridor', 'moving_objects', *COVER) if src == 'laser'
                   else case in ('weak_vision', 'unflagged_vision'))
        # Fixed and adaptive branches receive exactly the same faulty measurement.
        # The two visual cases have identical motion and differ only in reported health.
        drift = .075 * FAULT if damaged else 0.
        absolute = path(v + drift, w)
        for j, i in enumerate(range(0, len(TIME), stride)):
            t = TIME[i]
            receipt = t + delay + rng.uniform(-.006, .006)
            pose = absolute[i] + rng.normal(0., [.0006, .0006, .0007])
            fault = case if FAULT[i] else ''
            if fault == 'blackout':
                continue
            if fault == 'stale':
                receipt += .4
            if src == 'laser':
                events.append((receipt - .01, 'scan', t, scan(truth[i], fault, j)))
            else:
                epoch = int((case == 'epoch' and t >= 12.) or (case in COVER and t >= 16.))
                if epoch:
                    # A new visual origin changes both translation and orientation.
                    pose = np.array([5. - pose[1], pose[0] - 3., pose[2] + np.pi / 2])
                health = dict(state='tracking', reason='ok', epoch=epoch, tracked=102,
                              stereo=72, rejected=2, mean_reprojection_px=.7,
                              gyro_bias=.005, acc_bias=.13, speed_m_s=v[i])
                if fault == 'weak_vision':
                    health.update(tracked=16, stereo=8, mean_reprojection_px=2.7)
                if fault in COVER:
                    health.update(state='waiting', reason='stereo_window', tracked=0, stereo=0)
                    events.append((receipt, 'health', t, health))
                    continue
                events.append((receipt + .002 * (-1)**j, 'health', t, health))
            events.append((receipt, src, t, pose))
    return truth, sorted(events, key=lambda event: event[0])


def replay(cfg, case, events, live=False):
    run = Associations(cfg, has_scan=True, has_health=True, live=live)
    rows = []
    for receipt, key, stamp, value in events:
        run.expire(receipt)
        if key == 'base':
            rows.append(run.fusion.base(Observation(stamp, receipt, value)))
        elif key == 'health':
            run.health(receipt, stamp, value)
        elif key == 'scan':
            run.scan(receipt, stamp, value)
        else:
            run.pose(key, Observation(stamp, receipt, value))
    if len(rows) != len(TIME) or any(r is None for r in rows):
        raise ValueError(f'Lost a chassis output during {case}')
    if not np.array_equal([r['time_s'] for r in rows], TIME):
        raise ValueError('Output timestamps differ from the chassis clock')
    return rows


def evaluate(cfg, case, seed, check_live=False):
    truth, events = samples(case, seed)
    rows = replay(cfg, case, events)
    if check_live:
        live = replay(cfg, case, events, live=True)
        for key in ('adaptive_x', 'adaptive_y', 'adaptive_yaw'):
            # Every synthetic run starts at the odom origin.
            if not np.allclose([r[key] for r in live], [r[key] for r in rows], rtol=0, atol=1e-10):
                raise ValueError(f'{case}/{seed}: online {key} diverged from reference')
    for mode in MODES:
        p = np.array([[r[mode + '_' + axis] for axis in ('x', 'y', 'yaw')] for r in rows])
        if not np.isfinite(p).all():
            raise ValueError(f'Invalid {mode} output during {case}')
        err = np.linalg.norm(p[:, :2] - truth[:, :2], axis=1)
        yield dict(case=case, seed=seed, mode=mode, outputs=len(p),
                   rmse_cm=100 * np.sqrt(np.mean(err**2)),
                   yaw_rmse_deg=np.rad2deg(np.sqrt(np.mean((p[:, 2] - truth[:, 2])**2))),
                   final_cm=100 * err[-1],
                   peak_step_cm=100 * np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1).max())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=PACKAGE / 'config/adaptive.yaml')
    parser.add_argument('--seeds', type=int, default=5)
    parser.add_argument('--check-live', action='store_true',
                        help='Compare every live pose to the offline adaptive branch')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.seeds < 1 or args.output.exists():
        parser.error('Use at least one seed and a new CSV path')
    cfg = yaml.safe_load(args.config.read_text())
    data = []
    for case in CASES:
        rows = [r for seed in range(args.seeds) for r in evaluate(cfg, case, seed, args.check_live)]
        data.extend(rows)
        mean = {k: np.mean([r['rmse_cm'] for r in rows if r['mode'] == k])
                for k in ('base', 'fixed', 'adaptive')}
        print(f'{case:20s}', ' '.join(f'{k}={v:.3f}cm' for k, v in mean.items()), flush=True)
    with args.output.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=data[0].keys())
        writer.writeheader()
        writer.writerows(data)


if __name__ == '__main__':
    main()
