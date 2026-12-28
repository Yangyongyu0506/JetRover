"""Message-level fusion checks. No ROS graph or hardware required."""

from copy import deepcopy
import json
from math import cos, pi, sin
import os
from pathlib import Path
import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest
import yaml

from ugv_localization.offline import FRAMES
from ugv_localization.online import OnlineFusion
from ugv_localization.stream import BASE, CAMERA, LIDAR, MotionStream


CFG = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/adaptive.yaml').read_text())
START = 1_798_375_930_123_456_789


def ns(t):
    return START + round(t*1e9)


def header(frame, t):
    sec, nanosec = divmod(ns(t), 10**9)
    return Obj(frame_id=frame, stamp=Obj(sec=sec, nanosec=nanosec))


def vec(x=0., y=0., z=0.):
    return Obj(x=x, y=y, z=z)


def quat(yaw=0.):
    return Obj(x=0., y=0., z=sin(yaw/2), w=cos(yaw/2))


def odom(src, t, x, y=0., yaw=0.):
    frame, child = FRAMES[src]
    return Obj(header=header(frame, t), child_frame_id=child,
               pose=Obj(pose=Obj(position=vec(x, y), orientation=quat(yaw))),
               twist=Obj(twist=Obj(linear=vec(.2), angular=vec())))


def tf(*edges):
    return Obj(transforms=[Obj(header=header(a, 0.), child_frame_id=b,
                               transform=Obj(translation=vec(), rotation=quat()))
                           for a, b in edges])


def health(t, **changes):
    info = dict(stamp=ns(t-.01)*1e-9, epoch=0, state='tracking', reason='ok',
                tracked=100, stereo=60, rejected=1, mean_reprojection_px=.4,
                current_inliers=50, gyro_bias=.01, acc_bias=.12)
    info.update(changes)
    return Obj(data=json.dumps(info))


def scan(t, direction=-1):
    return Obj(header=header('base_lidar_link', t), angle_min=0.,
               angle_increment=direction*2*pi/480, range_min=.02,
               range_max=25., ranges=[2.]*480)


@pytest.fixture
def files(tmp_path):
    # Make the VINS body and footprint coincide with identity mounting TF.
    rectified, settings = tmp_path/'rectified.json', tmp_path/'vio.yaml'
    rig = dict(R=np.eye(3).tolist(), T_m=[0., 0., 0.])
    rectified.write_text(json.dumps(dict(rect_left_to_rgb=rig)))
    settings.write_text('td: -0.01\nbody_T_cam0:\n   data: '
                        '[0,0,1,0, -1,0,0,0, 0,-1,0,0, 0,0,0,1]\n')
    return rectified, settings


@pytest.fixture
def engine(files):
    f = OnlineFusion(CFG, *files)
    f.receive('/tf_static', tf(BASE, CAMERA, LIDAR), 0)
    for i in range(21):
        t = .02*i
        f.receive('/odom/raw', odom('base', t, .2*t), ns(t+.001))
    return f


def test_nonzero_initial_pose_rejection_and_clock_rewind(files):
    f = OnlineFusion(CFG, *files)
    assert f.receive('/odom/raw', odom('base', 0., 99.), 0) is None
    initial = odom('base', .5, 3., -2., pi/2)
    first = f.receive('/odom/raw', initial, ns(.501))
    assert first['stamp_ns'] == ns(.5)
    assert first['adaptive_x'] == 3. and first['adaptive_yaw'] == pytest.approx(pi/2)
    assert f.receive('/odom/raw', initial, ns(.502)) is None
    assert f.receive('/odom/raw', odom('base', .49, 3.), ns(.503)) is None
    assert f.receive('/odom/raw', odom('base', .51, 3.), ns(.8)) is None
    resumed = f.receive('/odom/raw', odom('base', .82, 3., -1.94, pi/2), ns(.821))
    assert resumed['adaptive_y'] == pytest.approx(-1.94)
    report = f.status(ns(1.12))
    assert report['base']['reason'] == 'stale'
    assert report['base']['outputs'] == 2 and report['base']['rejected'] == 3
    reset = f.receive('/odom/raw', odom('base', .1, -4.), ns(.101))
    assert reset['adaptive_x'] == -4.
    assert f.status(ns(.102))['clock_resets'] == 1


@pytest.mark.parametrize('direction,offset', [(-1, .08), (1, -.075)])
def test_scan_clock_both_orders_and_mixed_profile(engine, direction, offset):
    for i, t in enumerate([.21, .31]):
        raw = t-offset
        pair = [('/scan', scan(raw, direction)), ('/odom/laser', odom('laser', raw, .24*t))]
        for j, (topic, msg) in enumerate(pair if i else reversed(pair)):
            assert engine.receive(topic, msg, ns(.402+i*.01+j*.001)) is None
    info = engine.status(ns(.414))['laser']
    assert info['offset_ms'] == pytest.approx(1000*offset)
    assert info['age_s'] == pytest.approx(.104) and info['updates'] == 1
    gain = info['gain'][0]
    assert 0 < gain < CFG['gain']['laser'][0]
    out = engine.receive('/odom/raw', odom('base', .42, .084), ns(.421))
    assert out['adaptive_x'] == pytest.approx(.084+.004*gain)
    engine.receive('/scan', scan(.4, -direction), ns(.43))
    assert engine.status(ns(.44))['laser']['reason'] == 'mixed_scan_clock'
    assert 'laser' not in engine.stream.fusion.previous


def test_visual_td_reset_epoch_missing_and_weak_tracking(engine):
    for i, t in enumerate([.20, .28, .36]):
        pair = [('/vins/health', health(t, current_inliers=6 if i == 2 else 50)),
                ('/vins/odometry', odom('vins', t, .25*t))]
        for topic, msg in pair if i % 2 else reversed(pair):
            engine.receive(topic, msg, ns(.402+i*.004))
        info = engine.status(ns(.403+i*.004))['vins']
        assert info['age_s'] == pytest.approx(.403+i*.004-t-.015)
        if i == 1:
            assert 0 < info['gain'][0] < CFG['gain']['vins'][0]
    assert info['updates'] == 1 and info['reason'] == 'suppressed'
    assert info['gain'] == [0.]*3
    engine.receive('/vins/health', health(.37, state='reset', reason='lost_tracks'), ns(.412))
    assert engine.status(ns(.413))['vins']['reason'] == 'reset_lost_tracks'
    engine.receive('/vins/odometry', odom('vins', .38, -20.), ns(.414))
    engine.receive('/vins/health', health(.38, epoch=1), ns(.415))
    info = engine.status(ns(.416))['vins']
    assert info['reason'] == 'anchor' and info['epoch'] == 1 and info['updates'] == 1
    engine.receive('/vins/odometry', odom('vins', .39, -21.), ns(.418))
    assert engine.status(ns(.45))['vins']['reason'] == 'missing_quality'
    assert 'vins' not in engine.stream.fusion.previous


def test_invalid_inputs_do_not_poison_next_chassis_update(engine):
    for invalid in ('{', '[]', 'null', '{"stamp":NaN}', health(.31, gyro_bias=np.nan).data):
        engine.receive('/vins/health', Obj(data=invalid), ns(.402))
        assert engine.status(ns(.402))['vins']['reason'] == 'invalid_health'
    bad = scan(.24)
    bad.angle_increment = float('nan')
    engine.receive('/scan', bad, ns(.404))
    assert engine.status(ns(.405))['laser']['reason'] == 'invalid_scan'
    bad = odom('base', .42, .084)
    bad.twist.twist.angular.z = float('inf')
    assert engine.receive('/odom/raw', bad, ns(.421)) is None
    bad = odom('base', .42, np.nan)
    assert engine.receive('/odom/raw', bad, ns(.422)) is None
    bad.header.frame_id = 'map'
    assert engine.receive('/odom/raw', bad, ns(.423)) is None
    assert engine.status(ns(.424))['base']['reason'] == 'wrong_frame'
    out = engine.receive('/odom/raw', odom('base', .44, .088), ns(.441))
    assert out['adaptive_x'] == pytest.approx(.088)
    json.dumps(engine.status(ns(.46)), allow_nan=False)


def test_tf_changes_and_gaps_do_not_bridge_old_measurements(engine):
    engine.receive('/vins/odometry', odom('vins', .28, .056), ns(.402))
    engine.receive('/vins/health', health(.28), ns(.402))
    assert 'vins' in engine.stream.fusion.previous
    changed = tf(CAMERA)
    changed.transforms[0].transform.translation.x = .25
    engine.receive('/tf_static', changed, ns(.403))
    assert 'vins' not in engine.stream.fusion.previous
    assert engine.status(ns(.404))['vins']['reason'] == 'extrinsics_changed'
    engine.receive('/vins/health', health(.36), ns(.405))
    engine.receive('/vins/odometry', odom('vins', .36, .072), ns(.406))
    assert engine.stream.fusion.previous['vins'].pose[0] == pytest.approx(.072-.25)
    lost = tf(LIDAR)
    lost.transforms[0].transform.rotation.w = 0.
    engine.receive('/tf_static', lost, ns(.407))
    assert not engine.status(ns(.408))['laser']['extrinsics']
    for t, x in [(.42, -10.), (1., 10.)]:
        out = engine.receive('/odom/raw', odom('base', t, x), ns(t+.001))
        assert out['adaptive_x'] == pytest.approx(.08)
    report = engine.status(ns(1.01))
    assert report['base']['discontinuities'] == 2
    assert not engine.stream.fusion.previous and not engine.stream.pending


def test_missing_tf_and_silence_do_not_stop_wheel_or_invent_motion(files):
    f = OnlineFusion(CFG, *files)
    f.receive('/vins/odometry', odom('vins', .1, 1.), ns(.15))
    assert f.status(ns(.16))['vins']['reason'] == 'missing_extrinsics'
    f.receive('/odom/laser', odom('laser', .09, 1.), ns(.2))
    assert f.status(ns(.23))['laser']['reason'] == 'missing_quality'
    assert f.status(ns(.3))['base']['outputs'] == 0
    f.receive('/odom/raw', odom('base', .32, 3.), ns(.321))
    report = f.status(ns(.8))
    assert report['base']['outputs'] == 1 and report['base']['reason'] == 'stale'
    for source in ('laser', 'vins'):
        assert report[source]['gain'] == [0.]*3 and report[source]['quality'] == 0.


def test_live_matches_offline_after_rebasing_and_remains_bounded(files):
    live = OnlineFusion(CFG, *files)
    cfg = deepcopy(CFG)
    cfg['laser_header'] = 'first_ray'
    cfg['offset_ms']['laser'] = 80
    reference = MotionStream(cfg, *files, START)
    events = [(0., '/tf_static', tf(BASE, CAMERA, LIDAR))]
    for i in range(501):
        t = i*.02
        events.append((t+.001, '/odom/raw', odom('base', t, 1., 2.+.2*t, pi/2)))
        if i % 5 == 0:
            events.extend([(t+.03, '/scan', scan(t-.08)),
                           (t+.04, '/odom/laser', odom('laser', t-.08, .19*t))])
        if i % 4 == 0 and not 100 <= i < 300:
            epoch = int(i >= 300)
            events.extend([(t+.12, '/vins/health', health(t-.015, epoch=epoch)),
                           (t+.121, '/vins/odometry', odom('vins', t-.015, .18*t+50*epoch))])
    for rx, topic, msg in sorted(events, key=lambda e: e[0]):
        out = live.receive(topic, msg, ns(rx))
        ref = reference.feed(topic, msg, ns(rx))
        if ref is None:
            assert out is None
        else:
            assert out['stamp_ns'] == ref['stamp_ns']
            assert out['adaptive_x'] == pytest.approx(1.-ref['adaptive_y'])
            assert out['adaptive_y'] == pytest.approx(2.+ref['adaptive_x'])
            assert out['adaptive_yaw'] == pytest.approx(pi/2+ref['adaptive_yaw'])
        assert not live.stream.fusion.updates
    report = live.status(ns(10.13))
    assert report['base']['outputs'] == 501
    assert min(live.updates.values()) > 50
    assert live.stream.fusion.modes == ('adaptive',)
    assert len(live.stream.fusion.history) < 40
    assert live.status(ns(11.))['vins']['gain'] == [0.]*3


def test_ros_odometry_keeps_stamp_and_instantaneous_twist():
    pytest.importorskip('rclpy')
    from nav_msgs.msg import Odometry
    from ugv_localization.node import odometry

    raw = Odometry()
    raw.header.frame_id, raw.child_frame_id = FRAMES['base']
    raw.header.stamp.sec, raw.header.stamp.nanosec = 123, 456
    raw.twist.twist.angular.z = -.32
    raw.pose.covariance[0] = .001
    out = odometry(raw, dict(adaptive_x=4., adaptive_y=2., adaptive_yaw=pi))
    assert out.header == raw.header and out.child_frame_id == raw.child_frame_id
    assert raw.pose.pose.position.x == 0. and out.pose.pose.position.x == 4.
    assert out.pose.pose.orientation.z == pytest.approx(1.)
    assert out.twist == raw.twist
    np.testing.assert_array_equal(out.pose.covariance, raw.pose.covariance)


def test_ros_chassis_burst_and_no_tf_or_control_publishers():
    rclpy = pytest.importorskip('rclpy')
    from nav_msgs.msg import Odometry
    from ugv_localization.node import FusionNode

    namespace = f'/ugv_fusion_test_{os.getpid()}'
    rclpy.init(args=['--ros-args', '-r', '__ns:='+namespace])
    node = None
    try:
        node = FusionNode()
        assert node.get_namespace() == namespace
        assert all(p.topic_name.split('/')[-1] not in ('cmd_vel', 'tf', 'tf_static')
                   for p in node.publishers)
        source = node.create_publisher(Odometry, 'odom/raw', 16)
        results = []
        node.create_subscription(Odometry, 'odom/fused', results.append, 16)
        deadline = time.monotonic()+4.
        while not source.get_subscription_count() or not node.output.get_subscription_count():
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.02)
        end = node.get_clock().now().nanoseconds
        stamps = [end-i*20_000_000 for i in reversed(range(8))]
        for t in stamps:
            sample = Odometry()
            sample.header.frame_id, sample.child_frame_id = FRAMES['base']
            sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(t, 10**9)
            sample.pose.pose.orientation.w = 1.
            sample.pose.pose.position.x = 3.
            source.publish(sample)
        deadline = time.monotonic()+2.
        while len(results) < len(stamps) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        assert [m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in results] == stamps
        assert all(m.pose.pose.position.x == 3. for m in results)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
