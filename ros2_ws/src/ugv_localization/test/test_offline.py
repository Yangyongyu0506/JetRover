"""Pure offline checks, including installation-independent synthetic trajectories."""

from copy import deepcopy
import csv
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from ugv_localization import offline
from ugv_localization.filter import increments, relative, run


CFG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/offline.yaml').read_text())


def test_reference_and_angle_wrap():
    a = np.array([[1, 2, np.pi/2], [1, 3, np.pi-.1], [1, 4, -np.pi+.1]])
    r = relative(a)
    np.testing.assert_allclose(r[:, :2], [[0, 0], [1, 0], [2, 0]], atol=1.e-9)
    assert r[2, 2] - r[1, 2] == pytest.approx(.2)


def test_rotation_about_base_with_lever_arm():
    yaw = np.linspace(0., 2*np.pi, 60)
    rotations = Rotation.from_euler('z', yaw)
    q = rotations.as_quat()
    arm = np.array([0.1, 0.02, .4])
    samples = list(enumerate(np.column_stack((rotations.apply(arm), q))))
    track = offline.poses(samples, offline.transform(np.eye(3), -arm))
    np.testing.assert_allclose(track[:, :2], 0., atol=1.e-9)
    np.testing.assert_allclose(relative(track)[:, 2], yaw)


def test_gaps_and_outliers():
    t = np.array([0., .1, .2, 2., 2.1])
    p = np.zeros((5, 3))
    p[:, 0] = [0., .01, 10., 10., 10.]
    stats = {}
    events = increments(t, p, 'base', CFG, stats)
    assert stats['spikes'] == 1
    assert stats['gaps'] == 1
    assert len(events) == 2
    r = run(t, events, CFG)
    assert r[3, 0] == r[2, 0]


def test_straight_and_vins_linear_only():
    t = np.arange(0., 10., .02)
    p = np.column_stack((t*.2, t*0, t*0))
    events = []
    for src, stride in [('base', 1), ('laser', 5), ('vins', 4)]:
        samples = increments(t[::stride], p[::stride], src, CFG, {})
        assert len(samples[0][2]) == (2 if src == 'vins' else 3)
        events.extend(samples)
    np.testing.assert_allclose(run(t, events, CFG), p, atol=.005)


def test_complete_csv_and_timing(tmp_path):
    start = 1_798_375_930_123_456_789
    samples = [(start+i*20_000_000, [0., 0., 0., 0., 0., 0., 1.]) for i in range(100)]
    rows = {'base': samples, 'laser': samples[::5], 'vins': samples[::4]}
    counts = dict(base={}, laser={}, vins={})
    with patch.object(offline, 'read_bag', return_value=(start, rows, {}, counts)), \
            patch.object(offline, 'body_to_footprint', return_value=np.eye(4)):
        out = tmp_path / 'valid'
        offline.analyze(tmp_path, out, CFG, None, None)
        d = json.loads((out / 'diagnostics.json').read_text())
        assert d['common_start_s'] == pytest.approx(.015)
        assert d['common_end_s'] == pytest.approx(1.825)
        with (out / 'trajectory.csv').open() as f:
            points = list(csv.DictReader(f))
        assert len(points) == 100 and int(points[0]['stamp_ns']) == start
        assert all(float(r['triple_yaw']) == 0. for r in points)
        cfg = deepcopy(CFG)
        cfg['offset_ms']['vins'] = 3000
        with pytest.raises(ValueError, match='No overlap'):
            offline.analyze(tmp_path, tmp_path / 'bad', cfg, None, None)
        rows['vins'] = []
        with pytest.raises(ValueError, match='vins'):
            offline.analyze(tmp_path, tmp_path / 'missing', CFG, None, None)


def test_base_yaw_only_rejects_laser_yaw_without_losing_linear_speed():
    cfg = deepcopy(CFG)
    cfg['base_yaw_only'] = True
    t = np.arange(0., 4., .1)
    p = np.column_stack((t*.2, t*0, t*.3))
    ev = increments(t, p, 'laser', cfg, {})
    assert len(ev[0][2]) == 2
    assert len(increments(t, p, 'base', cfg, {})[0][2]) == 3
    assert len(increments(t, p, 'laser', CFG, {})[0][2]) == 3
    result = run(t, ev, cfg)
    assert result[-1, 0] > .4
    np.testing.assert_allclose(result[:, 2], 0.)


def test_base_yaw_preserves_turns_with_irregular_intervals():
    cfg = dict(CFG, base_yaw_only=True)
    t = np.cumsum(np.tile([.011, .029, .019, .021], 130))
    h = np.cumsum(np.tile([.0, .06, .01, .02], 130))
    p = np.column_stack((t*0, t*0, np.angle(np.exp(1j*h))))
    events = increments(t, p, 'base', cfg, {})
    events += increments(t[::4], p[::4], 'laser', cfg, {})
    out = run(t, events, cfg)
    np.testing.assert_allclose(out[:, 2], h-h[0], atol=1e-10)
    np.testing.assert_allclose(out[:, :2], 0.)


def test_laser_clock_is_resolved_per_bag():
    cfg = deepcopy(CFG)
    newer = offline.clock_config(cfg, 'first_ray')
    assert newer['offset_ms']['laser'] == 80
    assert newer['offset_ms']['vins'] == 15
    for kind in ('publication', 'unobserved'):
        assert offline.clock_config(cfg, kind)['offset_ms']['laser'] == -75
    assert cfg == CFG
    custom = dict(offset_ms=dict(base=0, laser=0, vins=0))
    assert offline.clock_config(custom, 'first_ray')['offset_ms']['laser'] == 0
