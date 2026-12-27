"""Planar EKF on body-frame velocity observations derived from pose increments."""

import math

import numpy as np


def relative(poses):
    """Translate and rotate the recorded trajectory into the initial body frame."""
    x, y, yaw = poses.T
    c, s = math.cos(yaw[0]), math.sin(yaw[0])
    dx, dy = x - x[0], y - y[0]
    return np.column_stack((c*dx + s*dy, c*dy - s*dx, np.unwrap(yaw) - yaw[0]))


def increments(t, poses, source, cfg, stats):
    """Represent each independent interval once at its midpoint, in seconds."""
    x, y, yaw = poses.T
    h = np.unwrap(yaw)
    c, s = np.cos((h[:-1]+h[1:])/2), np.sin((h[:-1]+h[1:])/2)
    dx, dy, dt = np.diff(x), np.diff(y), np.diff(t)
    vx, vy = (dx*c + dy*s)/dt, (dy*c - dx*s)/dt
    wz = np.diff(h)/dt
    gaps = dt > cfg['max_gap_s']
    spikes = ((np.hypot(vx, vy) > cfg['max_speed_m_s'])
              | (np.abs(wz) > cfg['max_yaw_rate_rad_s']))
    stats.update(gaps=int(gaps.sum()), spikes=int((spikes & ~gaps).sum()),
                 max_gap_s=float(dt.max()), accepted=int((~(gaps | spikes)).sum()))
    if source == 'base':
        vy = np.zeros_like(vx)
    linear_only = source == 'vins' or (source == 'laser' and cfg.get('base_yaw_only', False))
    values = np.column_stack((vx, vy)) if linear_only else np.column_stack((vx, vy, wz))
    return [(t[i] + dt[i]/2, source, values[i]) for i in np.flatnonzero(~(gaps | spikes))]


class PlanarEKF:
    """State [x, y, unwrapped yaw, body vx, body vy, yaw rate]."""

    def __init__(self, cfg):
        self.x = np.zeros(6)
        self.P = np.diag([0., 0., 0., 1., 1., 1.])
        self.q = np.square(cfg['walk'])
        self.R = {k: np.diag(np.square(v)) for k, v in cfg['sigma'].items()}

    def predict(self, dt, base_rate=None):
        if dt <= 0:
            return
        if base_rate is not None:
            self.x[5] = base_rate
        _, _, yaw, u, v, w = self.x
        c, s = math.cos(yaw + dt*w/2), math.sin(yaw + dt*w/2)
        dx, dy = dt*(c*u-s*v), dt*(s*u+c*v)
        self.x[:3] += (dx, dy, dt*w)
        f = np.eye(6)
        f[0, 2:] = [-dy, dt*c, -dt*s, -dt*dy/2]
        f[1, 2:] = [dx, dt*s, dt*c, dt*dx/2]
        f[2, 5] = dt
        if base_rate is not None:
            # The recorded heading increment is a known input in this mode.
            f[:3, 5] = 0.
        self.P = f @ self.P @ f.T
        self.P[3:, 3:] += np.diag(self.q * dt)

    def update(self, source, z):
        sl = slice(3, 3 + len(z))
        innovation = z - self.x[sl]
        r = self.R[source][:len(z), :len(z)]
        gain = np.linalg.solve(self.P[sl, sl] + r, self.P[sl, :]).T
        self.x += gain @ innovation
        # Joseph form for numeric stability over long recordings.
        a = np.eye(6)
        a[:, sl] -= gain
        self.P = a @ self.P @ a.T + gain @ r @ gain.T


def run(times, events, cfg):
    """Merge sensors in measurement order and sample at every base timestamp."""
    result = np.zeros((len(times), 3))
    ekf = PlanarEKF(cfg)
    prev = last = times[0]
    ordered = sorted(events, key=lambda row: row[0])
    rates = None
    if cfg.get('base_yaw_only'):
        # Each accepted base midpoint belongs to exactly one base interval.
        # Reintegrating smoothed midpoint rates over irregular intervals can
        # otherwise change a complete turn even with no other yaw source.
        rates = np.zeros(len(times))
        for stamp, source, z in ordered:
            if source == 'base' and times[0] < stamp < times[-1]:
                rates[np.searchsorted(times, stamp)] = z[2]
    queue = iter(ordered)
    event = next(queue, None)
    fresh = True

    def advance(now):
        nonlocal prev, fresh
        if now - last > cfg['max_gap_s']:
            # Do not invent motion across a global outage.
            if fresh:
                ekf.x[3:] = 0.
                ekf.P[3:, :] = ekf.P[:, 3:] = 0.
                ekf.P[3:, 3:] = np.eye(3)
                fresh = False
        else:
            ekf.predict(now - prev, None if rates is None else rates[i])
        prev = now

    for i, t in enumerate(times):
        while event is not None and event[0] <= t:
            stamp, source, z = event
            if stamp >= times[0]:
                advance(stamp)
                ekf.update(source, z if rates is None else z[:2])
                last, fresh = stamp, True
            event = next(queue, None)
        advance(t)
        result[i] = ekf.x[:3]
    return result
