"""Shared, causal conversion of rover messages to chassis motion observations."""

import json
from math import atan2, hypot, isfinite
import re

import numpy as np
from scipy.spatial.transform import Rotation

from .incremental import Fusion, Observation
from .offline import FRAMES, TOPICS, camera_transforms, mounted_camera, transform, xyz
from .quality import Scan, visual_score


HEALTH = '/vins/health'
SCAN = '/scan'
EXTRINSICS = '/tf_static'


class Associations:
    """Match each auxiliary pose to its own quality, independent of callback order."""

    def __init__(self, cfg, has_scan, has_health, *, live=False):
        self.fusion = Fusion(cfg, live=live)
        self.enabled = dict(laser=has_scan, vins=has_health)
        self.pending = {}
        self.metrics = {}
        self.epoch = None
        self.last_health = -float('inf')

    def invalidate(self, source, receipt, stamp, reason, epoch=None):
        self.metrics.pop(source, None)
        self.pending.pop(source, None)
        self.fusion.reject(source, receipt, stamp, reason, epoch)

    def _match(self, source):
        pose = self.pending.get(source)
        info = self.metrics.get(source)
        if pose is None or info is None or abs(pose.stamp-info.stamp) > .002:
            return
        # Never make a correction visible before both messages arrived.
        pose.receipt = max(pose.receipt, info.receipt)
        pose.quality, pose.epoch = info.quality, info.epoch
        pose.scan, pose.details = info.scan, info.details
        self.fusion.observe(source, pose)
        self.pending.pop(source)
        self.metrics.pop(source)

    def expire(self, now):
        for source, pose in list(self.pending.items()):
            if now-pose.receipt > .025:
                self.pending.pop(source)
                self.fusion.reject(source, now, pose.stamp, 'missing_quality')

    def pose(self, source, sample):
        if not self.enabled[source]:
            sample.quality = self.fusion.cfg['unobserved_score']
            self.fusion.observe(source, sample)
            return
        old = self.pending.get(source)
        if old is not None:
            self.fusion.reject(source, sample.receipt, old.stamp, 'missing_quality')
        self.pending[source] = sample
        self._match(source)

    def health(self, receipt, stamp, info):
        epoch = info['epoch']
        if (not isinstance(epoch, int) or isinstance(epoch, bool)
                or not isinstance(info['state'], str)):
            raise ValueError('Invalid VINS epoch or state')
        state = info['state']
        if (not isfinite(stamp) or epoch < 0 or stamp < self.last_health
                or not -.02 <= receipt-stamp < self.fusion.cfg['age_s'][1]):
            self.invalidate('vins', receipt, stamp, 'invalid_health', epoch)
            return
        self.last_health = stamp
        if self.epoch != epoch:
            # Lower epochs with later stamps can follow a node restart.
            self.fusion.clear('vins')
            self.metrics.pop('vins', None)
            self.epoch = epoch
        if state != 'tracking':
            self.invalidate('vins', receipt, stamp, state+'_'+str(info['reason']), epoch)
            return
        q = visual_score(info, self.fusion.cfg['vins'])
        details = {name: info[name] for name in ('tracked', 'stereo', 'rejected',
                                                 'mean_reprojection_px', 'gyro_bias', 'acc_bias')}
        if 'current_inliers' in info:
            details['current_inliers'] = info['current_inliers']
        self.metrics['vins'] = Observation(stamp, receipt, (), q, epoch, details=details)
        self._match('vins')

    def scan(self, receipt, stamp, cloud):
        if not -.02 <= receipt-stamp < self.fusion.cfg['age_s'][1]:
            self.invalidate('laser', receipt, stamp, 'stale_scan')
            return
        q = cloud.score(self.fusion.cfg['laser'])
        details = dict(valid_fraction=cloud.valid_fraction,
                       occupied_fraction=cloud.occupied_fraction,
                       front_valid_fraction=cloud.front_valid_fraction,
                       visibility_q=cloud.visibility_score(self.fusion.cfg['laser']),
                       min_eigenvalue=cloud.min_eigenvalue,
                       front_near_fraction=cloud.front_near_fraction,
                       near_span_deg=cloud.near_span_deg, near_median_m=cloud.near_median_m,
                       near_q=cloud.obstruction_score(self.fusion.cfg['laser']))
        self.metrics['laser'] = Observation(stamp, receipt, (), q, scan=cloud, details=details)
        self._match('laser')


def pose_values(msg, extrinsic):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    rot = xyz(q) + [q.w]
    if not all(map(isfinite, xyz(p)+rot)) or abs(hypot(*rot)-1) > .01:
        raise ValueError('Invalid pose')
    R = Rotation.from_quat(rot).as_matrix()
    pt = R @ extrinsic[:3, 3] + xyz(p)
    R = R @ extrinsic[:3, :3]
    return pt[0], pt[1], atan2(R[1, 0], R[0, 0])


BASE = ('base_footprint', 'base_link')
LIDAR = ('base_link', 'base_lidar_link')
CAMERA = ('base_link', '3d_camera_link')
IDENTITY = np.eye(4)


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec*10**9 + stamp.nanosec


class MotionStream(Associations):
    """Handle exactly one message at its arrival time, without ROS graph dependencies."""

    def __init__(self, cfg, rectified, settings, origin, *, live=False,
                 has_scan=True, has_health=True):
        super().__init__(cfg, has_scan, has_health, live=live)
        self.origin = origin
        self.cfg = cfg
        self.offset = {k: v*.001 for k, v in cfg['offset_ms'].items()}
        self.profile = cfg.get('laser_header')
        if live:
            # Tentative until the first scan. No laser pose can be used alone.
            self.profile = None
            self.offset['laser'] = .001*cfg['first_ray_laser_ms']
        self.calibration = camera_transforms(rectified, settings)
        self.td = 0.
        if has_health:
            match = re.search(r'^td:\s*([^\s#]+)', settings.read_text(), re.M)
            if not match or not isfinite(float(match[1])):
                raise ValueError('Expected finite td in VINS settings')
            self.td = float(match[1])
        self.edges = {}
        self.lidar = self.extrinsic = None

    def reset_time(self, origin):
        """Start a new live clock domain without re-reading calibration files."""
        super().__init__(self.cfg, True, True, live=True)
        self.origin = origin
        self.profile = None
        self.offset['laser'] = .001*self.cfg['first_ray_laser_ms']

    def static_tf(self, msg, receipt):
        for tf in msg.transforms:
            key = tf.header.frame_id, tf.child_frame_id
            if key not in (BASE, CAMERA, LIDAR):
                continue
            q = tf.transform.rotation
            rot = xyz(q)+[q.w]
            pos = xyz(tf.transform.translation)
            if not all(map(isfinite, pos+rot)) or abs(hypot(*rot)-1.) > .01:
                self.edges.pop(key, None)
            else:
                self.edges[key] = transform(Rotation.from_quat(rot).as_matrix(), pos)
        lidar = camera = None
        if BASE in self.edges:
            if LIDAR in self.edges:
                lidar = self.edges[BASE] @ self.edges[LIDAR]
            if CAMERA in self.edges:
                camera = mounted_camera(self.edges, self.calibration)
        for source, old, new in (('laser', self.lidar, lidar), ('vins', self.extrinsic, camera)):
            if old is not None and (new is None or not np.allclose(old, new)):
                self.invalidate(source, receipt, receipt, 'extrinsics_changed')
        self.lidar, self.extrinsic = lidar, camera

    def _scan(self, msg, receipt, raw):
        if msg.header.frame_id != LIDAR[1]:
            self.invalidate('laser', receipt, receipt, 'wrong_frame')
            return
        if (not 1 <= len(msg.ranges) <= 8192 or not msg.angle_increment
                or not all(map(isfinite, (msg.angle_min, msg.angle_increment,
                                          msg.range_min, msg.range_max)))
                or not 0 <= msg.range_min < msg.range_max):
            self.invalidate('laser', receipt, receipt, 'invalid_scan')
            return
        profile = 'first_ray' if msg.angle_increment < 0 else 'publication'
        if self.profile is None:
            self.profile = profile
            if profile == 'publication':
                offset = self.cfg['offset_ms']['laser']*.001
                if 'laser' in self.pending:
                    self.pending['laser'].stamp += offset-self.offset['laser']
                self.offset['laser'] = offset
        if self.profile != profile:
            self.invalidate('laser', receipt, receipt, 'mixed_scan_clock')
            return
        stamp = (raw-self.origin)*1e-9 + self.offset['laser']
        if self.lidar is None:
            return  # A pose without its scan will expire as missing_quality.
        self.scan(receipt, stamp, Scan.from_ranges(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            self.lidar, self.cfg['laser']['near_limit_m']))

    def feed(self, topic, msg, ns):
        receipt = (ns-self.origin)*1e-9
        self.expire(receipt)
        if topic == EXTRINSICS:
            self.static_tf(msg, receipt)
            return
        if topic == HEALTH:
            try:
                info = json.loads(msg.data)
                stamp = (round(info['stamp']*1e9)-self.origin)*1e-9 - self.td + self.offset['vins']
                self.health(receipt, stamp, info)
            except (ValueError, TypeError, KeyError, OverflowError, RecursionError):
                self.invalidate('vins', receipt, receipt, 'invalid_health')
            return
        raw = stamp_ns(msg)
        source = 'laser' if topic == SCAN else TOPICS[topic]
        if raw <= 0 or not 0 <= msg.header.stamp.nanosec < 10**9:
            self.invalidate(source, receipt, receipt, 'invalid_stamp')
            return
        if topic == SCAN:
            self._scan(msg, receipt, raw)
            return
        stamp = (raw-self.origin)*1e-9 + self.offset[source]
        if (msg.header.frame_id, msg.child_frame_id) != FRAMES[source]:
            self.invalidate(source, receipt, stamp, 'wrong_frame')
            return
        if source == 'vins':
            speed = hypot(*xyz(msg.twist.twist.linear))
            if self.extrinsic is None:
                self.invalidate(source, receipt, stamp, 'missing_extrinsics')
                return
            if not isfinite(speed) or speed > self.cfg['max_speed_m_s']:
                self.invalidate(source, receipt, stamp, 'invalid_speed')
                return
        try:
            pose = pose_values(msg, self.extrinsic if source == 'vins' else IDENTITY)
        except ValueError:
            self.invalidate(source, receipt, stamp, 'invalid_pose')
            return
        sample = Observation(stamp, receipt, pose)
        if source != 'base':
            self.pose(source, sample)
            return
        row = self.fusion.base(sample)
        if row is not None:
            if self.fusion.live and len(self.fusion.history) == 1:
                # No auxiliary observation may bridge a chassis restart.
                self.metrics.clear()
                self.pending.clear()
            return dict(stamp_ns=raw, **row)
