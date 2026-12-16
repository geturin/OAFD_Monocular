"""One robust metric transform per ORB map, independent of ROS and wall-clock time."""
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Alignment:
    metres_per_unit: float
    offset_z: float
    inliers: int
    rmse: float

    def world(self, points, level):
        """Apply the same similarity to camera positions and map points (row vectors)."""
        return np.asarray(points) @ level.T * self.metres_per_unit + (0, 0, self.offset_z)


class TakeoffScale:
    """Fit height = scale * levelled_visual_z + offset on a flat takeoff surface.

    A monocular map can initialize halfway through takeoff. Its origin need not
    coincide with the floor. A single hover height cannot identify both unknowns.
    Only distinct, time-matched range measurements count as independent samples.
    """

    def __init__(self, min_span=0.20, min_samples=8, max_skew=0.09, window=10.0):
        self.min_span = min_span
        self.min_samples = min_samples
        self.max_skew = max_skew
        self.window = window
        self.ranges = deque(maxlen=400)
        self.samples = deque(maxlen=180)
        self.map_id = None
        self.alignment = None

    def reset(self, map_id=None):
        self.map_id = map_id
        self.samples.clear()
        self.ranges.clear()
        self.alignment = None

    def range(self, stamp, height):
        if not np.isfinite([stamp, height]).all() or not 0.12 <= height <= 3.0:
            return
        if self.ranges and stamp <= self.ranges[-1][0]:
            return
        self.ranges.append((stamp, height))

    def observe(self, map_id, stamp, z, airborne):
        if self.map_id is None:
            self.map_id = map_id
        if map_id != self.map_id:
            self.reset(map_id)
        if self.alignment:
            return self.alignment
        if not self.ranges or not np.isfinite([stamp, z]).all():
            return None
        t, height = min(self.ranges, key=lambda item: abs(item[0] - stamp))
        if abs(t - stamp) > self.max_skew:
            return None
        if self.samples and t <= self.samples[-1][0]:
            return None
        self.samples.append((t, z, height))
        while self.samples and t - self.samples[0][0] > self.window:
            self.samples.popleft()
        if airborne and len(self.samples) >= self.min_samples:
            self.alignment = self._fit()
        return self.alignment

    def _fit(self):
        _, z, h = np.asarray(self.samples).T
        # Theil-Sen initialization. Ignore pairs too close in height for ToF noise.
        i, j = np.triu_indices(len(h), k=1)
        dz, dh = z[j] - z[i], h[j] - h[i]
        valid = (np.abs(dh) >= self.min_span / 2) & (np.abs(dz) > 1e-6)
        if valid.sum() < self.min_samples:
            return None
        slope = np.median(dh[valid] / dz[valid])
        if not 1e-4 < slope < 1e4:
            return None
        offset = np.median(h - slope * z)
        keep = np.abs(h - slope * z - offset) <= 0.055
        if keep.sum() < max(self.min_samples, 0.7 * len(h)):
            return None
        z, h = z[keep], h[keep]
        if np.ptp(h) < self.min_span or np.ptp(z) < 1e-6:
            return None
        slope, offset = np.linalg.lstsq(np.column_stack((z, np.ones_like(z))), h, rcond=None)[0]
        error = np.sqrt(np.mean((slope * z + offset - h) ** 2))
        if not 1e-4 < slope < 1e4 or error > 0.035:
            return None
        return Alignment(float(slope), float(offset), len(h), float(error))
