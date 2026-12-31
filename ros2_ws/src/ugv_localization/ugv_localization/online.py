"""Bounded, single-trajectory fusion and diagnostics for live rover callbacks."""

from math import isfinite

from .offline import xyz
from .stream import EXTRINSICS, MotionStream


class OnlineFusion:
    """Keep the latest decision per source. Only valid chassis callbacks emit poses."""

    def __init__(self, cfg, rectified, settings):
        if cfg['offset_ms']['base'] != 0:
            raise ValueError('Live odometry must use the original chassis clock')
        self.stream = MotionStream(cfg, rectified, settings, 0, live=True)
        self.resets = 0
        self.now_ns = 0
        self._clear_status()

    def _clear_status(self):
        self.last = {}
        self.updates = dict(laser=0, vins=0)
        self.outputs = self.rejected = self.breaks = 0
        self.base_ns = None
        self.base_reason = 'missing'

    def _advance(self, ns):
        stream = self.stream
        if ns < self.now_ns:
            # A ROS time rewind starts a new trajectory. Keep the latched TF.
            stream.reset_time(ns)
            self._clear_status()
            self.resets += 1
        if self.now_ns == 0:
            stream.origin = ns
        self.now_ns = ns
        return (ns-stream.origin)*1e-9

    def _drain(self):
        decisions = self.stream.fusion.updates
        while decisions:
            row = decisions.popleft()
            source = row['source']
            if source == 'base':
                self.base_reason = row['reason']
                if self.base_reason in ('jump', 'gap'):
                    self.breaks += 1
                    self.last.clear()
                else:
                    self.rejected += 1
            else:
                self.last[source] = row
                if row['reason'] == 'update':
                    self.updates[source] += 1

    def receive(self, topic, msg, ns):
        now = self._advance(ns)
        if ns <= 0 and topic != EXTRINSICS:
            return
        if topic == '/odom/raw':
            twist = msg.twist.twist
            if not all(map(isfinite, xyz(twist.linear)+xyz(twist.angular))):
                self.stream.invalidate('base', now, now, 'invalid_twist')
                self._drain()
                return
        row = self.stream.feed(topic, msg, ns)
        if row is not None:
            self.base_ns = row['stamp_ns']
            self.outputs += 1
            self.base_reason = 'ok'
        self._drain()
        return row

    def status(self, ns):
        """Report the last actual gains, expiring them even during total silence."""
        now = self._advance(ns)
        stream = self.stream
        stream.expire(now)
        self._drain()
        limit = stream.cfg['age_s'][1]
        base_age = None if self.base_ns is None else (ns-self.base_ns)*1e-9
        stale = base_age is None or base_age >= limit
        base = dict(reason='stale' if stale and self.base_ns is not None else self.base_reason,
                    stamp_ns=self.base_ns, age_s=base_age, outputs=self.outputs,
                    rejected=self.rejected, discontinuities=self.breaks)
        report = dict(stamp_ns=ns, clock_resets=self.resets, base=base)
        for source in self.updates:
            row = self.last.get(source, {})
            age = now-row['stamp_s'] if row else None
            reason = row.get('reason', 'missing')
            if age is not None and age >= limit:
                reason = 'stale'
            if source == 'vins' and reason == 'update' and row['epoch'] != stream.epoch:
                reason = 'epoch'
            if stale and reason == 'update':
                reason = 'base_stale'
            active = reason == 'update'
            gains = [float(row['gain_'+axis]) for axis in ('x', 'y', 'yaw')] if active else [0.]*3
            info = dict(reason=reason, age_s=age, updates=self.updates[source],
                        quality=float(row['quality']) if active else 0., gain=gains,
                        offset_ms=1000.*stream.offset[source])
            for key in ('sensor_q', 'age_q', 'innovation_q', 'warm_q', 'slip_xy', 'slip_yaw',
                        'conflict_xy', 'conflict_yaw', 'near_q', 'visibility_q', 'overlap',
                        'speed_m_s', 'yaw_support', 'yaw_scale', 'pivot_rad_s',
                        'tracked', 'stereo', 'current_inliers', 'mean_reprojection_px'):
                if key in row:
                    info[key] = float(row[key])
            report[source] = info
        report['laser'].update(profile=stream.profile, extrinsics=stream.lidar is not None)
        report['vins'].update(epoch=stream.epoch, extrinsics=stream.extrinsic is not None)
        return report
