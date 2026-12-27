#!/usr/bin/env python3
"""Compare recorded rover trajectories in a common time window, offline only."""

import argparse
import csv
from html import escape
import json
from pathlib import Path

import numpy as np


MODES = {'base': '底盘', 'dual': '底盘 + RF2O', 'triple': '底盘 + RF2O + VINS'}
COLORS = ['#2369b3', '#dc6b1c', '#007e66']


def references(path):
    """Keep the scan and stereo estimates independent of the filter inputs."""
    result = {}
    with path.open(encoding='utf-8') as src:
        for row in csv.DictReader(src):
            key = row['bag']
            if key in result:
                raise ValueError(f'Duplicate reference for {key}')
            result[key] = {}
            for source in ('scan', 'stereo'):
                pose = [float(row[f'{source}_{field}']) for field in ('x_m', 'y_m', 'yaw_deg')]
                pose[2] += 360 * int(row['turns'])
                if not np.isfinite(pose).all():
                    raise ValueError(f'Invalid reference for {key}')
                result[key][source] = np.array(pose)
    return result


def align(t, pose):
    """Re-express planar poses in the median starting frame. Preserve full turns."""
    pose = pose.copy()
    pose[:, 2] = np.unwrap(pose[:, 2])
    origin = np.median(pose[t < t[0] + 1], axis=0)
    pose -= origin
    c, s = np.cos(origin[2]), np.sin(origin[2])
    pose[:, :2] = pose[:, :2] @ np.array([[c, -s], [s, c]])
    pose[:, 2] = np.rad2deg(pose[:, 2])
    return pose


def evaluate(folder, ref):
    diag = json.loads((folder / 'diagnostics.json').read_text())
    data = np.genfromtxt(folder / 'trajectory.csv', names=True, delimiter=',', ndmin=1)
    t = data['time_s']
    if not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError(f'{folder.name}: invalid trajectory timestamps')
    # A CSV timestamp is rounded to nanoseconds, including the boundary frame.
    mask = (t >= diag['common_start_s'] - 5e-10) & (t <= diag['common_end_s'] + 5e-10)
    t = t[mask]
    if len(t) < 2 or t[-1] - t[0] < 2:
        raise ValueError(f'{folder.name}: need at least two seconds of common coverage')
    rows, paths = [], []
    for key in MODES:
        pose = np.column_stack([data[f'{key}_{axis}'] for axis in ('x', 'y', 'yaw')])[mask]
        if not np.isfinite(pose).all():
            raise ValueError(f'{folder.name}: non-finite values in {key}')
        p = align(t, pose)
        end = np.median(p[t > t[-1] - 1], axis=0)
        paths.append(p[:, :2])
        row = dict(bag=folder.name, mode=key, start_s=t[0], end_s=t[-1], n=len(t),
                   max_gap_ms=np.diff(t).max() * 1000, x_m=end[0], y_m=end[1],
                   yaw_deg=end[2], peak_radius_m=np.linalg.norm(p[:, :2], axis=1).max())
        for source in ('scan', 'stereo'):
            delta = end - ref[source] if ref else None
            row[f'{source}_cm'] = np.hypot(*delta[:2]) * 100 if ref else None
            row[f'{source}_deg'] = delta[2] if ref else None
        rows.append(row)
    return rows, paths, diag


def chart(paths, ref):
    points = np.vstack([*paths, [0, 0], *(v[:2] for v in ref.values())])
    center = (points.max(axis=0) + points.min(axis=0)) / 2
    scale = 250 / max(np.ptp(points, axis=0).max(), .05)

    def screen(xy):
        return (xy - center) * [scale, -scale] + [190, 140]

    parts = ['<svg viewBox="0 0 380 305" role="img" aria-label="三条轨迹，车头初始朝右">']
    for path, color in zip(paths, COLORS):
        sample = path[np.linspace(0, len(path) - 1, min(1000, len(path)), dtype=int)]
        coords = ' '.join(f'{x:.2f},{y:.2f}' for x, y in screen(sample))
        parts.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.8" '
                     f'points="{coords}"/>')
    for point, color in [(np.zeros(2), '#122e40'), *[(p[:2], '#fff') for p in ref.values()]]:
        x, y = screen(point)
        parts.append(f'<circle cx="{x}" cy="{y}" r="3.5" stroke="#122e40" fill="{color}"/>')
    parts.append(f'<path d="M14 288h80" stroke="#122e40" stroke-width="2"/>'
                 f'<text x="103" y="292" font-size="12">{80/scale:.3f} m</text></svg>')
    return ''.join(parts)


def table(rows, average=False):
    def number(value):
        return '—' if value is None else f'{value:.2f}'

    keys = ['scan_cm', 'scan_deg', 'stereo_cm', 'stereo_deg']
    head = '<div class="table"><table><tr><th>估计来源</th>'
    if not average:
        keys.insert(0, 'yaw_deg')
        head += '<th>转角 °</th>'
    html = [head + '<th>激光差 cm</th><th>差值 °</th><th>双目差 cm</th><th>差值 °</th></tr>']
    for color, row in zip(COLORS, rows):
        html.append(f'<tr><th style="color:{color}">{MODES[row["mode"]]}</th>')
        for key in keys:
            html.append(f'<td>{number(row[key])}</td>')
        html.append('</tr>')
    return ''.join(html) + '</table></div>'


def summary(rows, config):
    offsets = config['offset_ms']
    yaw = '仅底盘' if config.get('base_yaw_only') else '底盘与 RF2O'
    heading = (f'<section><b>角速度来源为{yaw}</b>　·　时间修正量（毫秒）'
               f'　底盘 {offsets["base"]:+g}　RF2O {offsets["laser"]:+g}　'
               f'VINS {offsets["vins"]:+g}')
    moving = [r for r in rows if r['scan_cm'] is not None and '_static_' not in r['bag']]
    if moving:
        averages = []
        for mode in MODES:
            group = [r for r in moving if r['mode'] == mode]
            values = {key: np.mean([abs(r[key]) for r in group])
                      for key in ('scan_cm', 'scan_deg', 'stereo_cm', 'stereo_deg')}
            averages.append(dict(mode=mode, **values))
        heading += (f'<h3>{len(moving)//len(MODES)} 组有参考的行驶数据 · 终点平均绝对差</h3>'
                    + table(averages, average=True))
    return heading + '</section>'


PAGE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>UGV Rover · 离线融合对照</title>
<style>
body{font:15px/1.7 system-ui,sans-serif;max-width:1120px;padding:22px;margin:auto;
background:#f1f5f8;color:#122e40}header,section{padding:20px 24px;border-radius:14px;
background:white;margin:16px 0}header{background:#122e40;color:white}h1,h3,p{margin:.35em 0}
h3{overflow-wrap:anywhere}summary{cursor:pointer}.panel{display:grid;
grid-template-columns:35% minmax(0,1fr);align-items:center}.table{overflow:auto}
table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums}
th,td{white-space:nowrap;border-bottom:1px solid #dde6ed;text-align:right;padding:9px 5px}
th:first-child{text-align:left}svg{width:100%;background:#fafcfd}small{color:#597383}
@media(max-width:850px){.panel{display:block}svg{max-width:360px}body{padding:7px}}
</style><header><h1>UGV Rover · 离线融合对照</h1>
<p>同一录包对比底盘、双源与三源轨迹。每段按共同时间范围的首秒对齐，末秒取中位数。
实心点为起点，空心点为首尾配准参考。各图独立缩放。</p>
<p>位置差取平面距离，角度差为估计减参考并保留整圈。
激光和双目参考分别与 RF2O、VINS 共用传感器，仅用于交叉检查。无匹配参考时留空。</p></header>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Directory containing one subdirectory per bag')
    parser.add_argument('--references', type=Path, default=Path(__file__).with_name(
        'fusion_endpoints_20261227.csv'))
    args = parser.parse_args()
    refs = references(args.references)
    rows, sections, config = [], [], None
    for csv_file in sorted(args.run.glob('*/trajectory.csv')):
        folder = csv_file.parent
        ref = refs.get(folder.name, {})
        metrics, paths, diag = evaluate(folder, ref)
        if config is not None and config != diag['config']:
            parser.error('Cannot aggregate different configurations in the same directory')
        config = diag['config']
        gaps = ' / '.join(f'{diag["sources"][key]["max_gap_s"] * 1000:.1f}'
                          for key in ('base', 'laser', 'vins'))
        rows.extend(metrics)
        first = metrics[0]
        sections.append(
            f'<section><details open><summary><b>{escape(folder.name)}</b></summary>'
            f'<small>共同区间 {first["start_s"]:.2f} – {first["end_s"]:.2f} 秒'
            f'　·　{first["n"]} 帧　·　全包最大间隔（底盘 / RF2O / VINS） {gaps} ms</small>'
            f'<div class="panel">{chart(paths, ref)}{table(metrics)}</div></details></section>')
    if not rows:
        parser.error('no per-bag trajectory.csv found')
    with (args.run / 'metrics.csv').open('w', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    html = PAGE + summary(rows, config) + ''.join(sections) + '</html>'
    (args.run / 'report.html').write_text(html, encoding='utf-8')
    print(f'{len(sections)} bags evaluated in {args.run}')


if __name__ == '__main__':
    main()
