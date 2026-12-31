#!/usr/bin/env python3
"""Compare paired adaptive replays against the December 2026 field references."""

import argparse
import csv
from html import escape
import json
from pathlib import Path

import numpy as np

from evaluate_fusion import align, references


DRIVE = '20261231-132812-fusion_drive_01'
HERE = Path(__file__).parent


def cases():
    for bag, ref in references(HERE/'fusion_endpoints_20261227.csv').items():
        yield bag, ref['scan'], (-np.inf, np.inf)
    reliability = HERE/'fusion_reliability_reference.csv'
    refs = references(reliability)
    with reliability.open() as f:
        for row in csv.DictReader(f):
            yield (row['bag'], refs[row['bag']]['scan'],
                   (float(row['start_s']), float(row['end_s'])))
    # Static scan registrations from ld_validation_20261228 and the Dec 31
    # TF report. Include whole turns in the target, never wrap endpoint errors.
    yield '20261228-103811-ld_clock_01', [.195624, .054341, -354.50831], (6, 204)
    yield '20261228-104209-ld_drive_01', [-.299689, -.051953, 178.89598], (2.7, 155)
    yield DRIVE, [-.0343, -.0968, -361.63], (-np.inf, np.inf)


def load(folder, window):
    data = np.genfromtxt(folder/'trajectory.csv', names=True, delimiter=',')
    t = data['time_s']
    if not np.isfinite(t).all() or not (np.diff(t) > 0).all():
        raise ValueError(f'Invalid clock in {folder}')
    use = (t >= window[0]) & (t <= window[1])
    if np.ptp(t[use]) < 2:
        raise ValueError(f'Insufficient coverage in {folder}')
    pose = np.column_stack([data['adaptive_'+k] for k in ('x', 'y', 'yaw')])[use]
    if not np.isfinite(pose).all():
        raise ValueError(f'Invalid pose in {folder}')
    return t[use], align(t[use], pose)


def route(t, pose, ref):
    times, target = ref['time'], ref['main'].copy()
    if times[0] < t[0] or times[-1] > t[-1]:
        raise ValueError('Route exceeds replay coverage')
    target[:, 2] = np.degrees(np.unwrap(target[:, 2]))
    sample = np.column_stack([np.interp(times, t, axis) for axis in pose.T])
    # Fix only the initial frame. Preserve accumulated heading drift.
    c, s = np.cos(np.radians(sample[0, 2])), np.sin(np.radians(sample[0, 2]))
    sample -= sample[0].copy()
    sample[:, :2] = sample[:, :2] @ np.array([[c, -s], [s, c]])
    err = sample-target
    return err[:, 2], np.linalg.norm(err[:, :2], axis=1)*100


def chart(times, curves):
    bound = max(1., np.ceil(np.abs(curves).max()))
    x = 45 + 830*(times-times[0])/np.ptp(times)
    svg = ['<svg viewBox="0 0 900 240" role="img" aria-label="相对激光参考的航向差">',
           '<path d="M45 110H875" stroke="#9faeb8"/>']
    for start, end in ((71.18, 78.65), (168.43, 185.25)):
        left, right = np.interp([start, end], times, x)
        svg.append(f'<rect x="{left}" width="{right-left}" height="215" fill="#f8e3ce"/>')
    for y, color in zip(curves, ('#9c4d24', '#006e70')):
        points = ' '.join(f'{i:.1f},{j:.1f}' for i, j in zip(x, 110-96*y/bound))
        svg.append(f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"/>')
    for j, value in ((18, bound), (115, 0), (211, -bound)):
        svg.append(f'<text x="3" y="{j}">{value:g}°</text>')
    for sec in range(60, 340, 60):
        svg.append(f'<text x="{np.interp(sec, times, x)-16}" y="235">{sec}s</text>')
    return ''.join(svg)+'</svg>'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Parent of before/ and after/ replay folders')
    parser.add_argument('mapref', type=Path, help='Dec 31 mapref.npz from the TF analysis')
    args = parser.parse_args()
    ref = np.load(args.mapref)
    folders = [args.run/k for k in ('before', 'after')]
    rows, curves, rms = [], [], []
    for bag, target, window in cases():
        pair = [load(folder/bag, window) for folder in folders]
        if not np.array_equal(pair[0][0], pair[1][0]):
            raise ValueError(f'Unpaired chassis timestamps for {bag}')
        errors = []
        for t, pose in pair:
            d = np.median(pose[t > t[-1]-1], axis=0)-target
            errors.append([abs(d[2]), np.linalg.norm(d[:2])*100])
            if bag == DRIVE:
                yaw, position = route(t, pose, ref)
                curves.append(yaw)
                rms.append([np.sqrt(np.mean(v**2)) for v in (yaw, position)])
        row = f'<tr><td>{escape(bag[16:])}</td><td>{len(t):,}</td>'
        for old, new in np.array(errors).T:
            style = 'worse' if new > old+.005 else 'normal'
            row += f'<td>{old:.2f}</td><td class="{style}">{new:.2f}</td>'
        rows.append(row+'</tr>')
        print(bag, np.round(errors, 3).tolist())
    policy = json.loads((folders[1]/DRIVE/'diagnostics.json').read_text())['config']['yaw_motion']
    print('Route RMS', rms)
    report = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>三路里程计融合 · 航向回放对照</title>
<style>body{{max-width:940px;margin:4vh auto;padding:0 4%;font:16px/1.65 system-ui;color:#183648}}
h1,h2{{line-height:1.3}}strong,.normal{{color:#006e70}}.worse,b{{color:#9c4d24}}
table{{width:100%;white-space:nowrap;border-collapse:collapse;font-variant-numeric:tabular-nums}}
td,th{{text-align:right;padding:.35em .65em;border-bottom:1px solid #d6dfe4}}
td:first-child,th:first-child{{text-align:left}}div{{overflow:auto}}svg{{width:100%}}
pre{{white-space:pre-wrap;background:#f1f6f7;padding:1em}}</style>
<h1>三路里程计融合 · 航向回放对照</h1>
<p>2026 年 12 月实车录包 · 底盘、RF2O、VINS · 按消息到达顺序离线计算</p>
<h2>长程行驶 fusion_drive_01</h2>
<p>沿途航向 RMS 从 {rms[0][0]:.2f}° 变为 <strong>{rms[1][0]:.2f}°</strong>，
位置 RMS 从 {rms[0][1]:.2f} 变为 <strong>{rms[1][1]:.2f} cm</strong>。</p>
{chart(ref['time'], curves)}
<p><b>原自适应</b> 和 <strong>新自适应</strong> 相对激光路线的有符号航向差。
淡色带标出两次视觉失锁。使用 12 月 31 日 TF 报告的激光主参考，在首个参考时刻对齐，
按参考时间采样融合输出。没有补齐视觉缺口。</p>
<h2>首尾激光配准偏差</h2><div><table><thead><tr><th>录包</th><th>底盘帧</th>
<th>原航向 °</th><th>新航向 °</th><th>原位置 cm</th><th>新位置 cm</th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></div>
<p>棕色数字提示偏差增加。航向保留整圈后取绝对差，位置取平面距离。
两版在相同底盘时刻输出。可靠性、转停、LD 行驶分别取 20–425、6–204、2.7–155 秒，
其余使用全段。取首末一秒中位位姿，首尾配准和沿途参考独立计算。</p>
<h2>如何解读</h2><p>原版使用固定的常规航向增益和原有自适应门控。
新版按车速、角速度变化和观测质量调节航向。仅在激光与底盘同向时补偿近原地转角。
平移参数和时间补偿保持不变。以下为新版配置。</p>
<pre>{escape(json.dumps(policy, indent=2))}</pre>
<p>这些录包参与过参数选择，激光参考也与 RF2O 共用传感器。
结果仅用于回归比较，仍需在独立路线和不同温度下验证。</p></html>"""
    with (args.run/'yaw_fusion.html').open('x', encoding='utf-8') as f:
        f.write(report)


if __name__ == '__main__':
    main()
