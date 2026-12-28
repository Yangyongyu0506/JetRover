from pathlib import Path
import sys

from nav_msgs.msg import Odometry

sys.path.insert(0, str(Path(__file__).resolve().parent))
from time_aligner import Alignment, MS, sample, stamp  # noqa: E402


def msg(ms, x=0., sign=1.):
    m = Odometry()
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(ms*MS, 10**9)
    m.pose.pose.orientation.w = sign
    m.pose.pose.position.x = x
    m.twist.twist.linear.x = 2*x
    return m


def test_interpolation():
    a, b = msg(900, 1.), msg(920, 3., -1.)
    points = [(stamp(m), m) for m in (a, b)]
    out = sample(points, 910*MS, 30*MS)
    assert out.pose.pose.position.x == 2.
    assert out.twist.twist.linear.x == 4.
    assert out.pose.pose.orientation.w == 1.
    assert sample(points, 890*MS, 30*MS) is None
    assert sample(points, 930*MS, 30*MS) is None
    assert sample(points, 910*MS, 10*MS) is None
    b.child_frame_id = 'changed'
    assert sample(points, 910*MS, 30*MS) is None


def test_common_timestamp_and_no_republication():
    fit = Alignment(laser_ms=-75.)
    for src, t in [('optimized', 870), ('base', 920), ('vins', 895), ('base', 940)]:
        assert fit.feed(src, msg(t), 1000*MS) is None
    scan = msg(1000)
    assert fit.feed('laser', scan, 1001*MS) is None
    out = fit.feed('vins', msg(905), 1002*MS)
    assert set(out) == {'base', 'laser', 'vins'}
    assert all(stamp(x) == 925*MS for x in out.values())
    assert stamp(scan) == 1000*MS
    assert fit.feed('laser', scan, 1003*MS) is None
    assert fit.feed('laser', msg(999), 1003*MS) is None


def test_stale_optimizer_and_bad_data():
    fit = Alignment(laser_ms=-75.)
    for src, t in [('optimized', 600), ('base', 925), ('vins', 900), ('laser', 1000)]:
        assert fit.feed(src, msg(t), 1000*MS) is None
    assert 'optimized' not in fit.last
    assert fit.feed('optimized', msg(910, float('nan')), 1000*MS) is None
    assert fit.feed('optimized', msg(1400), 1000*MS) is None
    assert fit.feed('optimized', msg(1100), 1200*MS) is None
    assert fit.pending is None
    fit.feed('base', msg(400), 410*MS)
    assert fit.last == {'base': 400*MS}


def test_divergent_vins_clears_visual_history():
    for source in ('optimized', 'vins'):
        fit = Alignment(laser_ms=-75.)
        fit.feed('optimized', msg(860), 1000*MS)
        fit.feed('vins', msg(895), 1000*MS)
        bad = msg(910)
        bad.twist.twist.linear.z = 21.
        assert fit.feed(source, bad, 1000*MS) is None
        assert not fit.history['vins']
        assert 'optimized' not in fit.last


def test_first_ray_uses_one_positive_offset():
    fit = Alignment()
    for src, t in [('optimized', 980), ('base', 1060), ('vins', 1050), ('base', 1080)]:
        assert fit.feed(src, msg(t), 1090*MS) is None
    scan = msg(1000)
    assert fit.feed('laser', scan, 1115*MS) is None
    out = fit.feed('vins', msg(1060), 1116*MS)
    assert set(out) == {'base', 'laser', 'vins'}
    assert all(stamp(x) == 1080*MS for x in out.values())
    assert stamp(scan) == 1000*MS
    assert fit.feed('laser', scan, 1117*MS) is None
    # Reject stale raw messages even if adding the offset would hide their age.
    assert fit.feed('laser', msg(1100), 1360*MS) is None
    assert fit.pending is None
