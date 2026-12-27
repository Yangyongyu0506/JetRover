#!/usr/bin/env python3
"""Summarize causal corrections and compare only to supplied endpoint references."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from evaluate_fusion import align, references


def write(path, rows):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def outcomes(folder, ref, legacy, window=None):
    data = np.genfromtxt(folder/'trajectory.csv', names=True, delimiter=',', ndmin=1)
    t = data['time_s']
    if len(t) < 2 or np.any(np.diff(t) <= 0) or not np.isfinite(t).all():
        raise ValueError(f'{folder.name} needs increasing base times')
    streams = [(data, [k[:-2] for k in data.dtype.names if k.endswith('_x')])]
    start, end = t[0], t[-1]
    if legacy and (legacy/'diagnostics.json').is_file():
        stats = json.loads((legacy/'diagnostics.json').read_text())
        start = max(start, stats['common_start_s'])
        end = min(end, stats['common_end_s'])
        old = np.genfromtxt(legacy/'trajectory.csv', names=True, delimiter=',', ndmin=1)
        streams.append((old, ['triple']))
    if window is not None:
        start, end = max(start, window[0]), min(end, window[1])
    for track, modes in streams:
        t = track['time_s']
        mask = (t >= start-5e-10) & (t <= end+5e-10)
        t = t[mask]
        if len(t) < 2 or t[-1]-t[0] < 2:
            raise ValueError(f'{folder.name} needs two seconds of common coverage')
        for mode in modes:
            xyz = np.column_stack([track[mode+'_'+s] for s in ('x', 'y', 'yaw')])[mask]
            if not np.isfinite(xyz).all():
                raise ValueError(f'Nonfinite trajectory in {folder.name}/{mode}')
            pose = align(t, xyz)
            final = np.median(pose[t > t[-1]-1], axis=0)
            speed = np.linalg.norm(np.diff(pose[:, :2], axis=0), axis=1)/np.diff(t)
            row = dict(bag=folder.name, mode='legacy_ekf' if mode == 'triple' else mode,
                       reference_set='field' if window else ('historical' if ref else ''),
                       outputs=len(track), n=len(t), start_s=t[0], end_s=t[-1],
                       x_m=final[0], y_m=final[1],
                       yaw_deg=final[2], max_gap_ms=1000*np.diff(t).max(),
                       peak_step_speed_m_s=speed.max(), p99_step_speed_m_s=np.percentile(speed, 99))
            for sensor in ('scan', 'stereo'):
                delta = final-ref[sensor] if ref else None
                row[sensor+'_cm'] = np.linalg.norm(delta[:2])*100 if ref else None
                row[sensor+'_deg'] = abs(delta[2]) if ref else None
            yield row


def corrections(folder):
    with (folder/'updates.csv').open() as f:
        updates = list(csv.DictReader(f))
    for source in ('laser', 'vins'):
        selected = [r for r in updates if r['source'] == source]
        usable = ('update', 'stationary_hold', 'suppressed')
        epochs = sorted({int(r['epoch']) for r in selected
                         if r['epoch'] and r['reason'] in (*usable, 'quiet')})
        for epoch in [None, *epochs]:
            rows = [r for r in selected if epoch is None or r['epoch'] == str(epoch)]
            applied = [r for r in rows if r['reason'] in usable]
            times = [float(r['receipt_s']) for r in applied]
            row = dict(bag=folder.name, source=source, epoch=epoch if epoch is not None else 'all',
                       candidates=len(applied),
                       active=sum(r['reason'] == 'update' for r in applied),
                       suppressed=sum(r['reason'] == 'suppressed' for r in applied),
                       held=sum(r['reason'] == 'stationary_hold' for r in applied),
                       stationary=sum(r['reason'] == 'quiet' for r in rows),
                       first_receipt_s=times[0] if times else None,
                       last_receipt_s=times[-1] if times else None)
            for key in ('quality', 'gain_x', 'gain_y', 'gain_yaw'):
                values = [float(r[key]) for r in applied]
                row[key+'_mean'] = np.mean(values) if values else None
                row[key+'_p05'] = np.percentile(values, 5) if values else None
            yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--legacy', type=Path, help='Old EKF output with matching bag subfolders')
    parser.add_argument('--references', type=Path,
                        default=Path(__file__).with_name('fusion_endpoints_20261227.csv'))
    parser.add_argument('--field', type=Path,
                        default=Path(__file__).with_name('fusion_reliability_reference.csv'),
                        help='Additional separate reference windows with start_s and end_s')
    args = parser.parse_args()
    refs = references(args.references)
    field = references(args.field)
    if refs.keys() & field.keys():
        parser.error('Historical and field references must be disjoint')
    refs.update(field)
    with args.field.open() as f:
        windows = {row['bag']: (float(row['start_s']), float(row['end_s']))
                   for row in csv.DictReader(f)}
    metrics, scores = [], []
    for folder in sorted(args.output.iterdir()):
        if not (folder/'updates.csv').is_file():
            continue
        metrics.extend(outcomes(folder, refs.get(folder.name),
                                args.legacy/folder.name if args.legacy else None,
                                windows.get(folder.name)))
        scores.extend(corrections(folder))
    if not metrics:
        parser.error('No completed causal runs')
    write(args.output/'metrics.csv', metrics)
    write(args.output/'corrections.csv', scores)
    for group in ('historical', 'field'):
        for mode in sorted({r['mode'] for r in metrics}):
            comparable = [r for r in metrics if r['mode'] == mode and r['reference_set'] == group]
            if comparable:
                means = [np.mean([r[key] for r in comparable])
                         for key in ('scan_cm', 'stereo_cm', 'scan_deg', 'stereo_deg')]
                print(f'{group} {mode} ({len(comparable)}) scan/stereo cm then deg',
                      np.round(means, 3))


if __name__ == '__main__':
    main()
