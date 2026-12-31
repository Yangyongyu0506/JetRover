"""Causal, fixed-lag fusion of independent relative motions in SE(2)."""

from collections import deque
from dataclasses import dataclass, field
from math import atan2, cos, hypot, isfinite, sin

import numpy as np

from .quality import Scan, ramp, scan_overlap


MODES = ('base', 'fixed', 'laser_only', 'vins_only', 'scored', 'adaptive')
AXES = ('x', 'y', 'yaw')


def delta(a, b):
    """Pose of b in a, with a wrapped heading difference."""
    c, s = cos(a[2]), sin(a[2])
    x, y, yaw = b[0]-a[0], b[1]-a[1], b[2]-a[2]
    return c*x+s*y, c*y-s*x, atan2(sin(yaw), cos(yaw))


def midpoint(d):
    """Resolve displacement in the body axes at the middle of the interval."""
    x, y, yaw = d
    c, s = cos(yaw/2), sin(yaw/2)
    return np.array([c*x+s*y, c*y-s*x, yaw])


def integrate(poses, steps):
    """Apply a batch of body increments without wrapping accumulated turns."""
    x, y, h = poses.T
    dx, dy, dh = steps.T
    c, s = np.cos(h+dh/2), np.sin(h+dh/2)
    return np.column_stack((x+c*dx-s*dy, y+s*dx+c*dy, h+dh))


@dataclass
class Observation:
    stamp: float   # Corrected time, in seconds relative to the bag origin.
    receipt: float  # Latest required input's receipt time.
    pose: tuple
    quality: float = 1.
    epoch: int = None
    scan: Scan = None
    details: dict = field(default_factory=dict)


@dataclass
class Step:
    stamp: float
    raw: tuple
    increments: np.ndarray
    poses: np.ndarray


class Consensus:
    """Compare three measured motions over the same past time window."""

    def __init__(self, cfg, limit=None):
        self.cfg = cfg
        self.windows = {source: deque(maxlen=limit) for source in ('laser', 'vins')}

    def add(self, source, start, end, residual, reliability):
        window = self.windows[source]
        if reliability < self.cfg['min_quality']:
            window.clear()
            return
        if window and abs(window[-1][1]-start) > 1e-6:
            window.clear()
        window.append((start, end, residual))
        cutoff = end-self.cfg['window_s']-self.cfg['max_skew_s']
        while window and window[0][1] <= cutoff:
            window.popleft()

    def compare(self, source, fresh_after=-float('inf')):
        """Return support for correcting wheel slip and for suppressing this source."""
        own = self.windows[source]
        other = self.windows['laser' if source == 'vins' else 'vins']
        slip, faulty = np.zeros(3), np.zeros(3)
        if (not own or not other or other[-1][1] <= fresh_after
                or abs(own[-1][1]-other[-1][1]) > self.cfg['max_skew_s']):
            return slip, faulty
        end = min(own[-1][1], other[-1][1])
        start = max(own[0][0], other[0][0], end-self.cfg['window_s'])
        if end-start < self.cfg['min_span_s']:
            return slip, faulty

        def mean(seq):
            return sum((max(0., min(y, end)-max(x, start))*v
                        for x, y, v in seq), np.zeros(3))/(end-start)

        a, b = mean(own), mean(other)
        for group, limits in ((slice(0, 2), 'linear_m_s'), (slice(2, 3), 'angular_rad_s')):
            # a and b are each source minus wheel. Their difference cancels
            # wheel bias. No majority is formed when all three disagree.
            u, v, difference = (ramp(hypot(*value[group]), *self.cfg[limits])
                                for value in (a, b, a-b))
            slip[group] = min(u, v, 1-difference)
            faulty[group] = min(u, difference, 1-v)
        return slip, faulty


class Fusion:
    """One irreversible output per base callback, delayed corrections in recent history."""

    def __init__(self, cfg, *, live=False):
        self.cfg = cfg
        self.live = live
        self.modes = ('adaptive',) if live else MODES
        self.gains = {k: np.asarray(cfg['gain'][k], float) for k in ('laser', 'vins')}
        if (any(g.shape != (3,) or not np.all(np.isfinite(g)) or min(g) < 0
                for g in self.gains.values()) or max(sum(self.gains.values())) > 1):
            raise ValueError('Nominal gains must leave a nonnegative wheel share')
        self.consensus = Consensus(cfg['consensus'], limit=128 if live else None)
        self.peak = {k: np.asarray(cfg['consensus']['peak_gain'][k], float) for k in self.gains}
        if (any(g.shape != (3,) or not np.all(np.isfinite(g)) or np.any(g < self.gains[k])
                for k, g in self.peak.items()) or max(sum(self.peak.values())) > 1):
            raise ValueError('Peak gains must dominate nominal gains and leave wheel share')
        self.yaw_motion = cfg.get('yaw_motion')
        if self.yaw_motion is not None:
            policy = self.yaw_motion
            for key in ('speed_m_s', 'rate_difference_rad_s'):
                low, high = policy[key]
                if not 0 <= low < high < float('inf'):
                    raise ValueError(f'Invalid yaw_motion range: {key}')
            if not (0 <= policy['pivot_fraction'] <= .02
                    and 0 <= cfg['consensus']['min_quality'] < 1):
                raise ValueError('Invalid pivot correction or quality threshold')
            for source, gain in self.gains.items():
                slow, fast = policy[source]
                if not (0 <= slow <= 1 <= fast < float('inf')
                        and fast*gain[2] <= self.peak[source][2]):
                    raise ValueError(f'Invalid yaw_motion multipliers: {source}')
        self.stationary_since = None
        # The time window normally holds ~34 steps at 50 Hz. Also cap by
        # count so an input flood with tiny timestamp increments is bounded.
        self.history = deque(maxlen=128 if live else None)
        self.previous = {}
        self.run = {}
        # The node drains decisions after every callback. Only CSV replay
        # needs to keep every record and the five comparison trajectories.
        self.updates = deque(maxlen=8) if live else []
        self.last = {}
        self.seen = {}

    def clear(self, source):
        if source in self.consensus.windows:
            self.consensus.windows[source].clear()
        self.previous.pop(source, None)
        self.run.pop(source, None)
        self.last.pop(source, None)

    def reject(self, source, receipt, stamp, reason, epoch=None):
        self.clear(source)
        self.updates.append(dict(source=source, receipt_s=receipt, stamp_s=stamp,
                                 epoch=epoch, reason=reason, quality=0.))

    def _gate(self, source, sample):
        t = sample.stamp
        if (not all(isfinite(v) for v in (*sample.pose, t, sample.receipt))
                or not 0 <= sample.quality <= 1):
            return 'invalid'
        if not -.02 <= sample.receipt-t < self.cfg['age_s'][1]:
            return 'stale'
        if t <= self.seen.get(source, -float('inf')):
            return 'out_of_order'
        self.seen[source] = t
        return None

    def _jump(self, d, dt):
        return (hypot(*d[:2]) > self.cfg['max_speed_m_s']*dt
                or abs(d[2]) > self.cfg['max_yaw_rate_rad_s']*dt)

    def base(self, sample):
        """Emit the current pose only. Older emitted rows are never overwritten."""
        error = self._gate('base', sample)
        t, receipt = sample.stamp, sample.receipt
        if error:
            self.reject('base', receipt, t, error)
            return None
        steps = np.zeros((len(self.modes), 3))
        poses = np.zeros_like(steps)
        if not self.history:
            self.stationary_since = t
            if self.live:
                # Match the existing odom origin even on a mid-run restart.
                poses[:] = sample.pose
        else:
            past = self.history[-1]
            dt = t-past.stamp
            d = delta(past.raw, sample.pose)
            still = self.cfg['stationary']
            if (dt > self.cfg['max_gap_s'] or hypot(*d[:2]) > dt*still['max_speed_m_s']
                    or abs(d[2]) > dt*still['max_turn_rad_s']):
                self.stationary_since = t
            if dt > self.cfg['max_gap_s'] or self._jump(d, dt):
                # Do not connect observations across a chassis discontinuity.
                self.reject('base', receipt, t, 'gap' if dt > self.cfg['max_gap_s'] else 'jump')
                self.history.clear()
                for k in self.gains:
                    self.clear(k)
                poses = past.poses
            else:
                steps[:] = midpoint(d)
                poses = integrate(past.poses, steps)
        self.history.append(Step(t, sample.pose, steps, poses))
        cutoff = t - self.cfg['max_gap_s'] - self.cfg['age_s'][1] - .05
        while len(self.history) > 2 and self.history[1].stamp < cutoff:
            self.history.popleft()
        row = dict(time_s=t, receipt_s=receipt)
        for mode, pose in zip(self.modes, poses):
            row.update({mode+'_'+axis: v for axis, v in zip(AXES, pose)})
        for k in self.gains:
            stamp, quality = self.last.get(k, (-float('inf'), 0.))
            row[k+'_recent_q'] = quality if receipt-stamp < self.cfg['age_s'][1] else 0.
        return row

    def _wheel(self, stamp):
        """Interpolate only from wheel poses already received."""
        for i in range(1, len(self.history)):
            a, b = self.history[i-1], self.history[i]
            if a.stamp <= stamp <= b.stamp:
                u = (stamp-a.stamp)/(b.stamp-a.stamp)
                x, y = (a.raw[j]+u*(b.raw[j]-a.raw[j]) for j in (0, 1))
                return x, y, a.raw[2]+u*delta(a.raw, b.raw)[2]
        return None

    def _yaw_motion(self, source, start, end, p0, p1, wheel, sensor, quality, row):
        """Schedule yaw on the measured interval, including during delayed braking."""
        policy = self.yaw_motion
        dt = end-start
        speed = hypot(*wheel[:2])/dt
        driving = ramp(speed, *policy['speed_m_s'])
        mid = self._wheel((start+end)/2)
        # Compare half-interval turn rates to detect reversals hidden by a
        # near-zero net turn. Wrap the two angles independently at +/- pi.
        swing = 2*abs(delta(p0, mid)[2]-delta(mid, p1)[2])/dt
        disagreement = abs(wheel[2]-sensor[2])/dt
        steady = 1-ramp(max(swing, disagreement), *policy['rate_difference_rad_s'])
        support = steady*ramp(quality, self.cfg['consensus']['min_quality'], 1.)
        slow, fast = policy[source]
        scale = slow+(1-slow)*driving+(fast-1)*driving*support
        row.update(speed_m_s=speed, yaw_support=support, yaw_scale=scale)

        # Apply calibration once on non-overlapping laser intervals. Only
        # compensate the turn seen by both sensors, never opposing rotations.
        pivot = 0.
        if source == 'laser' and wheel[2]*sensor[2] > 0:
            common = min((wheel[2], sensor[2]), key=abs)
            pivot = common/dt*policy['pivot_fraction']*(1-driving)*support*quality
        return scale, pivot

    def _correct(self, start, end, source, residual, quality, actual, pivot):
        # Each interval is consumed once. A later correction from the other
        # sensor adds to the same raw-wheel baseline, never to a fused residual.
        if self.live:
            if not actual.any():
                return
            weights = actual[None, :]
        else:
            gain = self.gains[source]
            weights = np.zeros((len(MODES), 3))
            weights[MODES.index('fixed')] = gain
            weights[MODES.index(source+'_only')] = weights[MODES.index('scored')] = gain*quality
            weights[MODES.index('adaptive')] = actual
        correction = weights*residual
        correction[self.modes.index('adaptive'), 2] += pivot
        for i in range(1, len(self.history)):
            prior, step = self.history[i-1], self.history[i]
            if step.stamp <= start:
                continue
            overlap = min(step.stamp, end)-max(prior.stamp, start)
            if overlap > 0:
                step.increments += correction*overlap
            step.poses = integrate(prior.poses, step.increments)

    def observe(self, source, sample):
        """Fuse one auxiliary observation. Return an auditable decision."""
        error = self._gate(source, sample)
        t, receipt = sample.stamp, sample.receipt
        row = dict(source=source, receipt_s=receipt, stamp_s=t, epoch=sample.epoch,
                   age_s=receipt-t, quality=0., **sample.details)
        if self.live:
            row['sensor_q'] = sample.quality
        self.updates.append(row)
        if error or not self.history or t > self.history[-1].stamp:
            self.clear(source)
            row['reason'] = error or 'no_base'
            return row
        old = self.previous.get(source)
        self.previous[source] = sample
        if old is None or old.epoch != sample.epoch or t-old.stamp > self.cfg['max_gap_s']:
            self.consensus.windows[source].clear()
            self.run[source] = 0.
            self.last.pop(source, None)
            row['reason'] = 'anchor' if old is None else (
                'epoch' if old.epoch != sample.epoch else 'gap')
            return row

        dt = t-old.stamp
        p0, p1 = self._wheel(old.stamp), self._wheel(t)
        sensor = delta(old.pose, sample.pose)
        if p0 is None or p1 is None or self._jump(sensor, dt):
            self.clear(source)
            row['reason'] = 'no_base' if p0 is None or p1 is None else 'jump'
            return row
        wheel = delta(p0, p1)
        residual = (midpoint(sensor)-midpoint(wheel))/dt
        lin, yaw = hypot(*residual[:2]), abs(residual[2])
        innovation = 1-max(ramp(lin, *self.cfg['innovation_m_s']),
                           ramp(yaw, *self.cfg['innovation_rad_s']))
        row.update(start_s=old.stamp, dv_m_s=lin, dw_rad_s=yaw, innovation_q=innovation)
        if innovation <= 0:
            self.clear(source)
            row['reason'] = 'innovation'
            return row
        confidence = min(sample.quality, old.quality)
        if source == 'laser' and sample.scan is not None and old.scan is not None:
            support = scan_overlap(old.scan, sample.scan, wheel, self.cfg['laser'])
            row['overlap'] = support
            confidence = min(confidence, ramp(support, *self.cfg['laser']['overlap']))
        age = 1-ramp(max(receipt-t, old.receipt-old.stamp), *self.cfg['age_s'])
        if self.live:
            row.update(sensor_q=confidence, age_q=age)
        self.run[source] += dt
        warm = min(1., self.run[source]/self.cfg['recovery_s'])
        q = confidence*age*innovation*warm
        self.consensus.add(source, old.stamp, t, residual, confidence*age)
        # Suppress static sensor jitter when both chassis and observation are quiet.
        if (hypot(*wheel[:2]) < .001*dt and abs(wheel[2]) < .005*dt
                and hypot(*sensor[:2]) < .06*dt and abs(sensor[2]) < .1*dt):
            self.last.pop(source, None)
            row['reason'] = 'quiet'
            return row
        slip, faulty = self.consensus.compare(source, receipt-self.cfg['age_s'][1])
        nominal = self.gains[source]*q
        pivot = 0.
        if self.yaw_motion is not None and nominal[2] > 0:
            scale, pivot = self._yaw_motion(source, old.stamp, t, p0, p1, wheel, sensor, q, row)
            nominal[2] *= scale
            pivot *= (1-slip[2])*(1-faulty[2])
        actual = ((1-slip)*nominal + slip*self.peak[source]*confidence*age*warm)*(1-faulty)
        stationary = t-self.stationary_since >= self.cfg['stationary']['min_s']
        if stationary:
            # When stationary, each component needs sustained, independent
            # support from both sensors. A lone laser transient cannot move us.
            actual[slip < .5] = 0.
        if stationary or actual[2] == 0.:
            pivot = 0.
        row['pivot_rad_s'] = pivot
        active = bool(np.any(actual > 0.))
        reason = 'update' if active else ('stationary_hold' if stationary else 'suppressed')
        row.update(reason=reason, sensor_q=confidence, age_q=age, warm_q=warm,
                   scored_q=q, quality=q if active else 0., slip_xy=slip[0], slip_yaw=slip[2],
                   conflict_xy=faulty[0], conflict_yaw=faulty[2])
        for axis, gain in zip(AXES, actual):
            row['gain_'+axis] = gain
        self._correct(old.stamp, t, source, residual, q, actual, pivot)
        self.last[source] = (t, q if active else 0.)
        return row
