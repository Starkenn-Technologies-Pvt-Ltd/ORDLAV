# -*- coding: utf-8 -*-
"""
Ego speed from the radar's own point cloud.

Most returns on a road are stationary (road edge, poles, parked cars, signs).
Seen from a vehicle moving forward at v, a stationary return at azimuth a has
Doppler -v * cos(a). The speed that explains the most returns is the ego speed.

The radar's Doppler wraps: Orion v0.5 (MRR120 chirp, 65 us repetition, 128
chirps) only measures relative speed within +-15.17 m/s (+-54.6 km/h). A
stationary return seen at 60 km/h reads -16.7 m/s, which wraps to +13.6 m/s.
The fit compares speeds modulo the wrap, so it still finds v above the limit;
the cost is that several speeds can explain the same Doppler (v and roughly
v + 30.3 m/s straight ahead). Those are told apart by continuity: the vehicle
starts from rest and cannot change speed by 30 m/s between frames.

Coordinates follow the visualizer: lateral right +, range ahead +, Doppler
negative when closing.
"""

import math
from collections import deque

try:
    import numpy as np
except ImportError:          # pure-Python fallback below
    np = None

# Orion v0.5 unambiguous relative speed, m/s: 15.17 = 0.237 m/s bin x 64.
ORION_VMAX_MPS = 15.17


def wrap(v, vmax):
    """Fold a speed into [-vmax, vmax). vmax <= 0 means no wrapping."""
    if vmax <= 0:
        return v
    span = 2.0 * vmax
    return (v + vmax) % span - vmax


class EgoEstimator:
    """Per-frame fit with continuity and smoothing.

    update(points) takes (lateral, range, doppler) tuples and returns the
    estimate in m/s, or None while there is nothing trustworthy yet.
    """

    def __init__(self, vmax_mps=ORION_VMAX_MPS, max_speed_mps=45.0, step_mps=0.1,
                 tol_mps=0.4, min_inliers=6, min_share=0.3, alpha=0.35,
                 hold_frames=25, max_jump_mps=3.0, window_frames=3):
        self.vmax = vmax_mps
        self.max_speed = max_speed_mps
        self.step = step_mps
        self.tol = tol_mps
        self.min_inliers = min_inliers
        self.min_share = min_share
        self.alpha = alpha
        self.hold_frames = hold_frames
        self.max_jump = max_jump_mps
        # The radar reports a few dozen points a frame at most; pooling the
        # last few frames (0.24 s at 12.5 fps) gives the fit enough returns.
        self.window_frames = max(1, int(window_frames))
        self.reset()

    def reset(self):
        self.speed = None
        self.inliers = 0
        self.stale = 0          # frames since the last accepted fit
        self._recent = deque(maxlen=self.window_frames)

    def _scores(self, points):
        cosines = []
        for lateral, range_m, doppler in points:
            if range_m <= 0.5:
                continue
            cosines.append((math.cos(math.atan2(lateral, range_m)), doppler))
        n_steps = int(round(self.max_speed / self.step)) + 1
        if np is not None and cosines:
            v = np.arange(n_steps) * self.step
            c = np.array([x[0] for x in cosines])
            d = np.array([x[1] for x in cosines])
            r = d[None, :] + v[:, None] * c[None, :]
            if self.vmax > 0:
                r = np.mod(r + self.vmax, 2.0 * self.vmax) - self.vmax
            counts = (np.abs(r) < self.tol).sum(axis=1)
            return [(i * self.step, int(counts[i])) for i in range(n_steps)], len(cosines)
        scores = []
        for i in range(n_steps):
            v = i * self.step
            score = 0
            for c, doppler in cosines:
                if abs(wrap(doppler + v * c, self.vmax)) < self.tol:
                    score += 1
            scores.append((v, score))
        return scores, len(cosines)

    def _refine(self, v, points):
        """Sub-step estimate: the mean speed each inlier implies."""
        implied = []
        for lateral, range_m, doppler in points:
            if range_m <= 0.5:
                continue
            c = math.cos(math.atan2(lateral, range_m))
            r = wrap(doppler + v * c, self.vmax)
            if abs(r) < self.tol and c > 0.2:
                implied.append(v - r / c)
        return sum(implied) / len(implied) if implied else v

    def update(self, points):
        self._recent.append(list(points))
        pooled = [p for frame in self._recent for p in frame]
        scores, n = self._scores(pooled)
        best = max((s for _, s in scores), default=0)
        accepted = None
        if n and best >= self.min_inliers and best >= self.min_share * n:
            # Peaks within 80 % of the best are all plausible; the wrap makes
            # one Doppler pattern fit several speeds.
            peaks = [v for i, (v, s) in enumerate(scores)
                     if s >= 0.8 * best
                     and (i == 0 or s >= scores[i - 1][1])
                     and (i == len(scores) - 1 or s >= scores[i + 1][1])]
            if self.speed is None:
                accepted = min(peaks)            # vehicles start from rest
            else:
                near = min(peaks, key=lambda v: abs(v - self.speed))
                # Plain ascending order would pick the lowest alias; continuity
                # picks the one next to the last estimate.
                if abs(near - self.speed) <= self.max_jump * (1 + self.stale):
                    accepted = near
            if accepted is not None:
                self.inliers = best
                accepted = self._refine(accepted, pooled)
        if accepted is None:
            self.stale += 1
            if self.stale > self.hold_frames:
                self.reset()
            return self.speed
        self.stale = 0
        self.speed = accepted if self.speed is None else (
            self.speed + self.alpha * (accepted - self.speed))
        return self.speed
