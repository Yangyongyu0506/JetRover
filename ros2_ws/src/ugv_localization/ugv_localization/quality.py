"""Observable quality signals for asynchronous planar odometry."""

from dataclasses import dataclass
from math import cos, isfinite, sin

import numpy as np
from scipy.spatial import cKDTree


def ramp(value, low, high):
    """Clip a linear confidence ramp to the closed unit interval."""
    return max(0., min(1., (value-low)/(high-low)))


def visual_score(info, policy):
    """Weakest-link score for a validated stereo-inertial estimate."""
    tracked, stereo, rejected, error, gyro, acc = (
        float(info[key]) for key in ('tracked', 'stereo', 'rejected', 'mean_reprojection_px',
                                     'gyro_bias', 'acc_bias'))
    if not all(isfinite(v) and v >= 0 for v in (tracked, stereo, rejected, error, gyro, acc)):
        raise ValueError('Invalid VINS health metric')
    # A well-populated historical window can hide a weak latest frame.
    # Older recordings have no current-frame metric, so keep their old score.
    support = 1.
    if 'current_inliers' in info:
        current = float(info['current_inliers'])
        if not isfinite(current) or current < 0:
            raise ValueError('Invalid VINS current-frame inliers')
        support = ramp(current, *policy['current_inliers'])
    return min(support, ramp(tracked, *policy['tracks']), ramp(stereo, *policy['stereo']),
               1-ramp(error, *policy['error_px']),
               1-ramp(rejected/max(tracked, 1.), *policy['outlier_fraction']),
               1-ramp(gyro, *policy['gyro_bias']), 1-ramp(acc, *policy['acc_bias']))


@dataclass
class Scan:
    points: np.ndarray
    valid_fraction: float
    occupied_fraction: float
    min_eigenvalue: float
    front_near_fraction: float = 0.
    near_span_deg: float = 0.
    near_median_m: float = None
    front_valid_fraction: float = 1.

    @staticmethod
    def near_field(ranges, bearings, valid, limit):
        """Coverage and contiguous span of near returns in the forward 120 degrees."""
        front = (bearings >= -60.) & (bearings < 60.)
        near = front & valid & (ranges < limit)
        visibility = float(valid[front].mean()) if np.any(front) else 0.
        if not np.any(near):
            return 0., 0., None, visibility
        # All beams are in the denominator. A few close rays amid missing
        # returns, or a narrow bracket, must not look like broad occlusion.
        def counts(mask):
            sector = ((bearings[mask]+60.)/10.).astype(int).clip(0, 11)
            return np.bincount(sector, minlength=12)

        total = counts(front)
        covered = (total >= 3) & (counts(near) >= .65*total)
        run = longest = 0
        for close in covered:
            run = run+1 if close else 0
            longest = max(longest, run)
        return (float(near.sum()/front.sum()), 10.*longest,
                float(np.median(ranges[near])), visibility)

    @classmethod
    def from_ranges(cls, ranges, angle_min, increment, lo, hi, base_lidar, near_limit=.30):
        """Keep finite rays. Estimate angular coverage and normal diversity."""
        r = np.asarray(ranges, dtype=float)
        theta = angle_min + increment*np.arange(len(r))
        valid = np.isfinite(r) & (r >= lo) & (r <= hi) & (r > 0.)
        yaw = np.arctan2(base_lidar[1, 0], base_lidar[0, 0])
        bearings = (np.rad2deg(theta+yaw)+180.) % 360.-180.
        proximity = cls.near_field(r, bearings, valid, near_limit)
        ok = valid & (r >= .12) & (r <= 10.)
        # Leave gaps in the ordered cloud so a missing beam cannot join two surfaces.
        xy = np.where(ok, r, np.nan)[:, None] * np.column_stack((np.cos(theta), np.sin(theta)))
        xy = xy @ base_lidar[:2, :2].T + base_lidar[:2, 3]
        sectors = np.unique(np.floor((theta[ok] % (2*np.pi)) * (24/(2*np.pi))))
        chord = np.diff(xy, axis=0)
        length = np.linalg.norm(chord, axis=1)
        close = (length > .005) & (length < .16)
        # Rotating all line tangents by 90 degrees preserves the two eigenvalues.
        tangent = chord[close] / length[close, None]
        geometry = 0.
        if len(tangent) >= 24:
            geometry = float(np.linalg.eigvalsh(tangent.T @ tangent / len(tangent))[0])
        return cls(xy[ok], float(ok.sum()) / max(1, len(ok)), len(sectors)/24, geometry,
                   *proximity)

    def obstruction_score(self, policy):
        if self.near_median_m is None:
            return 1.
        severity = (min(ramp(self.front_near_fraction, *policy['near_fraction']),
                        ramp(self.near_span_deg, *policy['near_span_deg']))
                    * (1-ramp(self.near_median_m, *policy['near_depth_m'])))
        # A close wall can still constrain motion. Never veto a scan for
        # proximity alone. Geometry and motion agreement remain independent.
        return 1-(1-policy['near_floor'])*severity

    def visibility_score(self, policy):
        # Invalid or missing returns are distinct from measured near returns.
        support = ramp(self.front_valid_fraction, *policy['front_valid_fraction'])
        return policy['near_floor'] + (1-policy['near_floor'])*support

    def score(self, policy):
        return min(self.obstruction_score(policy), self.visibility_score(policy),
                   ramp(self.valid_fraction, *policy['valid_fraction']),
                   ramp(self.occupied_fraction, *policy['occupied_fraction']),
                   ramp(self.min_eigenvalue, *policy['min_eigenvalue']))


def scan_overlap(prev, curr, base_motion, policy):
    """Symmetric inlier support after compensating for measured chassis motion."""
    if not len(prev.points) or not len(curr.points):
        return 0.
    dx, dy, yaw = base_motion
    c, s = cos(yaw), sin(yaw)
    current = curr.points @ np.array([[c, s], [-s, c]]) + [dx, dy]

    def support(a, b):
        radius = policy['inlier_m'] + policy['inlier_per_m'] * np.linalg.norm(a, axis=1)
        return float(np.mean(cKDTree(b).query(a)[0] <= radius))

    return min(support(prev.points, current), support(current, prev.points))
