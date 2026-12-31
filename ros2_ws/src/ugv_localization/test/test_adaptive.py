"""Causal, frame-independent checks for rover fusion. No live topics required."""

from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
import yaml

from ugv_localization.adaptive import Associations, replay_time
from ugv_localization.incremental import Fusion, Observation, delta
from ugv_localization.quality import Scan, scan_overlap, visual_score


CFG = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/adaptive.yaml').read_text())


def wheel(t):
    return Observation(t, t+.001, (.2*t, 0., 0.))


def running():
    f = Fusion(CFG)
    for t in range(21):
        f.base(wheel(t*.02))
    return f


def good(epoch=0):
    return dict(epoch=epoch, state='tracking', reason='ok', tracked=105, stereo=78, rejected=2,
                mean_reprojection_px=.7, gyro_bias=.005, acc_bias=.13, speed_m_s=.2)


def test_delayed_update_causal_and_no_repeated_correction():
    f = running()
    past = f.base(wheel(.42))
    f.observe('laser', Observation(.25, .43, (10., 8., np.pi/2)))
    q = f.observe('laser', Observation(.35, .435, (10., 8.025, np.pi/2)))
    row = f.base(wheel(.44))
    # Sensor moved 25 mm and wheel 20 mm over exactly this earlier interval.
    assert row['adaptive_x'] == pytest.approx(.088+.005*q['gain_x'])
    assert row['fixed_x'] == pytest.approx(.088+.005*CFG['gain']['laser'][0])
    assert past['adaptive_x'] == pytest.approx(.084)
    assert row['adaptive_y'] == pytest.approx(0., abs=1e-12)
    assert row['vins_only_x'] == pytest.approx(.088)
    for i in range(23, 130):
        last = f.base(wheel(.02*i))
    assert last['adaptive_x']-row['adaptive_x'] == pytest.approx((129-22)*.004)
    assert last['laser_recent_q'] == 0.
    assert len(f.history) < 40


def test_intervals_compare_to_historical_motion_during_braking():
    f = Fusion(CFG)
    for i in range(26):
        t = i*.02
        f.base(Observation(t, t, (min(t, .36)*.2, 0., 0.)))
    f.observe('laser', Observation(.26, .501, (.052, 0., 0.)))
    row = f.observe('laser', Observation(.36, .502, (.072, 0., 0.)))
    assert row['dv_m_s'] < 1e-12


def test_epoch_and_weak_tracking_do_not_bridge_gaps():
    a = Associations(CFG, False, True)
    a.fusion = running()
    # Health first, then pose. New epochs can have arbitrarily different origins.
    a.health(.401, .24, good())
    a.pose('vins', Observation(.24, .402, (0., 0., 0.)))
    a.pose('vins', Observation(.32, .406, (12., -8., -2.)))
    a.health(.407, .32, good(1))
    assert [r['reason'] for r in a.fusion.updates] == ['anchor', 'anchor']
    a.health(.408, .36, dict(good(1), state='waiting', reason='weak_tracks'))
    a.health(.409, .40, good(1))
    a.pose('vins', Observation(.40, .410, (13., -8., -2.)))
    assert a.fusion.updates[-1]['reason'] == 'anchor'
    assert a.fusion.base(wheel(.42))['adaptive_x'] == pytest.approx(.084)


def test_no_health_and_missing_sample_are_different():
    a = Associations(CFG, False, True)
    a.pose('vins', Observation(.1, .21, (0., 0., 0.)))
    a.health(.215, .18, good())
    a.expire(.25)
    assert a.fusion.updates[-1]['reason'] == 'missing_quality'
    b = Associations(CFG, False, False)
    b.fusion = running()
    b.pose('vins', Observation(.24, .402, (0., 0., 0.)))
    b.pose('vins', Observation(.32, .403, (.02, 0., 0.)))
    assert b.fusion.updates[-1]['sensor_q'] == CFG['unobserved_score']


def test_late_bad_and_missing_sources_keep_chassis_alive():
    f = running()
    for t, receipt, reason in ((.1, .41, 'stale'), (.5, .42, 'stale'), (.48, .5, 'no_base')):
        row = f.observe('laser', Observation(t, receipt, (1., 1., 0.)))
        assert row['reason'] == reason
    assert f.observe('vins', Observation(.4, .51, (np.nan, 0., 0.)))['reason'] == 'invalid'
    assert f.base(wheel(.54))['adaptive_x'] == pytest.approx(.108)


def test_discontinuities_and_frozen_sensor():
    f = running()
    f.observe('laser', Observation(.3, .41, (0., 0., 0.)))
    assert f.observe('laser', Observation(.3, .42, (0., 0., 0.)))['reason'] == 'out_of_order'
    f.observe('vins', Observation(.25, .421, (0., 0., 0.)))
    assert f.observe('vins', Observation(.35, .422, (9., 0., 0.)))['reason'] == 'jump'
    assert f.base(wheel(.50))['adaptive_x'] == pytest.approx(.1)
    assert f.base(wheel(1.))['adaptive_x'] == pytest.approx(.1)
    assert f.updates[-1]['reason'] == 'gap'


def test_short_angular_distance_keeps_turn_direction():
    d = delta((0, 0, np.pi-.03), (0, 0, -np.pi+.07))
    assert d[2] == pytest.approx(.1)
    f = Fusion(CFG)
    for i in range(501):
        yaw = i*.02 + 3
        final = f.base(Observation(i*.02, i*.02, (0, 0, np.arctan2(np.sin(yaw), np.cos(yaw)))))
    assert final['adaptive_yaw'] == pytest.approx(10.)


def test_visual_quality_gates_and_monotonicity():
    p = CFG['vins']
    assert visual_score(good(), p) == 1.
    assert 0 < visual_score(dict(good(), stereo=14), p) < 1
    assert visual_score(dict(good(), mean_reprojection_px=4.), p) == 0.
    assert visual_score(dict(good(), rejected=85), p) == 0.
    with pytest.raises(ValueError):
        visual_score(dict(good(), gyro_bias=float('nan')), p)


def test_current_frame_limits_quality_despite_strong_historical_tracks():
    p = CFG['vins']
    assert visual_score(dict(good(), current_inliers=6), p) == 0.
    assert visual_score(dict(good(), current_inliers=18), p) == pytest.approx(.5)
    assert visual_score(dict(good(), current_inliers=50), p) == visual_score(good(), p)
    with pytest.raises(ValueError):
        visual_score(dict(good(), current_inliers=np.nan), p)


def test_replacement_receipts_require_the_source_clock_or_an_explicit_delay():
    start = 1_798_384_352_000_000_000
    length = 90_000_000_000
    frame = start + 3_000_000_000
    rx = frame + 105_000_000
    assert replay_time(frame, rx, 0, start, length, None) == rx
    with pytest.raises(ValueError):
        replay_time(frame, rx + 1000*length, 0, start, length, None)
    assert replay_time(frame, rx + 1000*length, 0, start, length, 120) == frame + 120_000_000
    assert replay_time(frame, rx, rx + 50_000_000, start, length, 120) == rx + 50_000_000
    with pytest.raises(ValueError):
        replay_time(frame + 10*length, rx, 0, start, length, 120)


def test_laser_degradation_from_geometry_and_scene_change():
    n = 480
    th = np.arange(n)*2*np.pi/n
    p = CFG['laser']

    def scan(ranges):
        return Scan.from_ranges(ranges, 0., 2*np.pi/n, .02, 25., np.eye(4))

    room = scan(1.5/np.maximum(abs(np.sin(th)), abs(np.cos(th))))
    corridor = scan(1./np.maximum(abs(np.cos(th)), .001))
    empty = scan(np.full(n, np.nan))
    assert room.score(p) == pytest.approx(1.)
    assert corridor.score(p) < .1
    assert empty.score(p) == 0.
    moved = Scan(room.points-[.3, 0], .9, 1., .3)
    assert scan_overlap(room, moved, (.3, 0., 0.), p) == 1.
    assert scan_overlap(room, scan(np.full(n, 4.)), (0., 0., 0.), p) == 0.


def test_visual_confidence_changes_only_the_adaptive_modes():
    f = running()
    for t, x in [(.22, 0.), (.32, .032)]:
        q = f.observe('vins', Observation(t, .2+.98*t, (x, 0., 0.), quality=.05))
    row = f.base(wheel(.54))
    assert q['quality'] < .05
    assert row['base_x'] == row['laser_only_x'] < row['adaptive_x'] < row['fixed_x']
    assert row['vins_only_x'] == row['adaptive_x']


def test_reject_excessive_nominal_shares():
    cfg = deepcopy(CFG)
    cfg['gain']['laser'][0] = 1.1
    with pytest.raises(ValueError):
        Fusion(cfg)


def test_stationary_chassis_ignores_spurious_motion_with_both_sensors_weak():
    f = Fusion(CFG)
    for i in range(41):
        t = .02*i
        f.base(Observation(t, t+.001, (0., 0., 0.)))
    for src in ('laser', 'vins'):
        f.observe(src, Observation(.60, .805, (0., 0., 0.), .35))
        record = f.observe(src, Observation(.70, .81, (.01, 0., 0.), .35))
        assert record['reason'] == 'stationary_hold'
        assert record['gain_x'] == record['gain_y'] == record['gain_yaw'] == 0.
    pose = f.base(Observation(.82, .821, (0., 0., 0.)))
    assert pose['adaptive_x'] == 0.
    assert pose['fixed_x'] > pose['scored_x'] > 0.


def test_zero_quality_does_not_count_as_applied():
    f = running()
    f.observe('vins', Observation(.24, .401, (0., 0., 0.)))
    row = f.observe('vins', Observation(.32, .402, (.025, 0., 0.), 0.))
    assert row['reason'] == 'suppressed'
    assert row['gain_x'] == 0.
    pose = f.base(wheel(.42))
    assert pose['adaptive_x'] == pose['base_x']
    assert pose['fixed_x'] > pose['base_x']


@pytest.mark.parametrize('v_laser,v_vins,quality,case', [
    (.20, .28, 1., 'vision_bias'),
    (.12, .12, 1., 'wheel_slip'),
    (.12, .12, .3, 'weak'),
])
def test_agreement_uses_only_causal_overlapping_high_quality_motion(v_laser, v_vins, quality, case):
    f = Fusion(CFG)
    # 10 Hz lidar and 12.5 Hz visual updates arrive at different delays.
    events = [(i*.02+.001, 'base', i*.02, .20) for i in range(70)]
    events.extend((i*.1+.09, 'laser', i*.1, v_laser) for i in range(12))
    events.extend((i*.08+.12, 'vins', i*.08, v_vins) for i in range(15))
    for rx, src, t, speed in sorted(events):
        obs = Observation(t, rx, (speed*t, 0., 0.), quality)
        if src == 'base':
            f.base(obs)
        else:
            f.observe(src, obs)
    rows = [r for r in f.updates if r['source'] == 'vins' and 'gain_x' in r]
    assert not any(r['slip_xy'] or r['conflict_xy'] for r in rows if r['stamp_s'] < .35)
    if case == 'vision_bias':
        assert rows[-1]['conflict_xy'] > .99 and rows[-1]['gain_x'] < .001
    elif case == 'wheel_slip':
        assert rows[-1]['slip_xy'] > .99
        assert rows[-1]['gain_x'] > CFG['gain']['vins'][0]
    else:
        assert rows[-1]['slip_xy'] == 0.
        assert rows[-1]['gain_x'] < CFG['gain']['vins'][0]*.4
    assert not np.any(f.consensus.compare('vins', fresh_after=1.2))
    f.clear('laser')
    assert not np.any(f.consensus.compare('vins'))


def test_associations_reject_expired_health_before_pose():
    a = Associations(CFG, False, True)
    a.fusion = running()
    a.health(.41, .10, good())
    assert a.fusion.updates[-1]['reason'] == 'invalid_health'
    assert 'vins' not in a.metrics


def test_unsupported_interval_restarts_with_new_anchor():
    f = Fusion(CFG)
    for i in range(60):
        t = i*.02
        f.base(wheel(t))
        if i == 10:
            f.observe('vins', Observation(.18, t+.005, (0., 0., 0.)))
        if i == 53:
            row = f.observe('vins', Observation(1., t+.005, (12., 2., 0.)))
            assert row['reason'] == 'gap'
    assert f.history[-1].poses[-1, 0] == pytest.approx(59*.02*.2)


def test_front_obstruction_uses_mount_and_unfiltered_returns_without_blinding_on_walls():
    n = 480
    a = np.arange(n)*2*np.pi/n
    mount = np.eye(4)
    mount[:2, :2] = [[0., -1.], [1., 0.]]
    bearing = (np.rad2deg(a)+90.+180.) % 360.-180.
    p = CFG['laser']

    def cloud(ranges):
        return Scan.from_ranges(ranges, 0., 2*np.pi/n, .02, 25., mount)

    blocked = cloud(np.where(abs(bearing) < 60, .09, 2.))
    assert blocked.front_near_fraction > .98
    assert blocked.near_span_deg == 120
    assert blocked.near_median_m == pytest.approx(.09)
    assert blocked.obstruction_score(p) == pytest.approx(.20)
    for mask, distance in ((abs(bearing) < 14, .08), (abs(bearing) > 120, .08),
                           (abs(bearing) < 60, .005)):
        assert cloud(np.where(mask, distance, 2.)).obstruction_score(p) == 1.
    missing = cloud(np.where(abs(bearing) < 60, .005, 2.))
    assert missing.front_valid_fraction < .02
    assert missing.visibility_score(p) == pytest.approx(.20)
    assert missing.obstruction_score(p) == 1.
    wall = cloud(np.minimum(2., .19/np.maximum(.001, np.cos(np.deg2rad(bearing)))))
    assert .5 < wall.obstruction_score(p) <= 1.
    f = running()
    for t in (.21, .31):
        record = f.observe('laser', Observation(t, .41, (.22*t, 0., 0.),
                                                blocked.score(p), scan=blocked))
    assert record['sensor_q'] <= .2
    assert record['gain_x'] <= CFG['gain']['laser'][0]*.2


def yaw_interval(source, speed, rate, measured, *, quality=1., reversal=False,
                 live=False, cfg=CFG):
    f = Fusion(cfg, live=live)
    # End the measured interval at 0.6 s, then stop before the aid arrives.
    for i in range(36):
        t = .02*i
        u = min(.6, t)
        yaw = rate*u + (.02 if reversal and i == 25 else 0.)
        f.base(Observation(t, t, (speed*u, 0., yaw)))
        if i == 22:
            f.observe(source, Observation(.4, .44, (.4*speed, 0., .4*rate), quality))
            # Simulate a previously warmed-up sensor.
            f.run[source] = 1.
    row = f.observe(source, Observation(.6, .71, (.6*speed, 0., .4*rate+.2*measured), quality))
    out = f.base(Observation(.72, .72, (.6*speed, 0., .6*rate)))
    return row, out


@pytest.mark.parametrize('source', ['laser', 'vins'])
def test_yaw_boost_uses_measured_motion_and_respects_quality(source):
    original = deepcopy(CFG)
    original.pop('yaw_motion')
    old, baseline = yaw_interval(source, -.2, 0., .02, cfg=original)
    new, out = yaw_interval(source, -.2, 0., .02)
    assert new['speed_m_s'] == pytest.approx(.2)
    assert new['gain_yaw'] == pytest.approx(.16)
    assert out['adaptive_yaw'] == pytest.approx(.16*.02*.2)
    assert baseline['adaptive_yaw'] == pytest.approx(old['gain_yaw']*.02*.2)
    assert new['gain_x'] == old['gain_x'] and new['gain_y'] == old['gain_y']
    assert out['scored_yaw'] == baseline['scored_yaw']
    assert yaw_interval(source, .2, 0., .02, quality=.5)[0]['yaw_scale'] == 1.
    assert yaw_interval(source, .2, 0., .02, reversal=True)[0]['yaw_scale'] == 1.
    assert yaw_interval(source, .2, 0., .15)[0]['yaw_scale'] == 1.


@pytest.mark.parametrize('direction', [-1., 1.])
def test_steady_pivot_calibration_once_in_adaptive_only(direction):
    w = .5*direction
    for live in (False, True):
        row, out = yaw_interval('laser', 0., w, w, live=live)
        assert row['gain_yaw'] == pytest.approx(.01)
        assert row['pivot_rad_s'] == pytest.approx(.004*w)
        assert out['adaptive_yaw'] == pytest.approx(.6*w+.2*.004*w)
        if not live:
            assert out['fixed_yaw'] == pytest.approx(.6*w)
    assert yaw_interval('vins', 0., w, w)[0]['pivot_rad_s'] == 0.
    assert yaw_interval('laser', 0., w, w, quality=.5)[0]['pivot_rad_s'] == 0.
    assert yaw_interval('laser', 0., w, w, reversal=True)[0]['pivot_rad_s'] == 0.
    assert yaw_interval('laser', 0., .01, -.01)[0]['pivot_rad_s'] == 0.


@pytest.mark.parametrize('key,value', [('speed_m_s', [.1, .1]), ('laser', [1., 6.]),
                                       ('pivot_fraction', float('nan'))])
def test_invalid_yaw_motion_config(key, value):
    cfg = deepcopy(CFG)
    cfg['yaw_motion'][key] = value
    with pytest.raises(ValueError):
        Fusion(cfg)
