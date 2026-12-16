"""FLU geometry. Quaternions are always in ROS x,y,z,w order."""
from collections import deque
import math

import cv2
import numpy as np


def pitch_matrix(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotation(q):
    q = np.asarray(q, dtype=float)
    length = np.linalg.norm(q)
    if not np.isfinite(length) or length < 1e-8:
        raise ValueError("Invalid camera orientation")
    x, y, z, w = q / length
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def quaternion(matrix):
    vector = cv2.Rodrigues(matrix)[0].ravel()
    angle = np.linalg.norm(vector)
    if angle < 1e-8:
        return np.array([0., 0., 0., 1.])
    return np.r_[vector * (math.sin(angle / 2) / angle), math.cos(angle / 2)]


def fit_inverse(prediction, depth, minimum=12):
    """Robustly fit 1/metric_z = a*raw_midas + b. Return None on degeneracy."""
    x, z = np.asarray(prediction, dtype=float), np.asarray(depth, dtype=float)
    valid = np.isfinite(x) & np.isfinite(z) & (z > 0.15) & (z < 15)
    if valid.sum() < minimum:
        return None
    x, y = x[valid], 1.0 / z[valid]
    # A wall can supply most of the keypoints. Generate hypotheses across
    # inverse-depth quantiles rather than sampling neighboring pixels on it.
    order = np.argsort(x)
    subset = order[np.linspace(0, len(x) - 1, min(24, len(x)), dtype=int)]
    i, j = np.triu_indices(len(subset), k=max(1, len(subset) // 5))
    i, j = subset[i], subset[j]
    dx = x[j] - x[i]
    spread = np.median(np.abs(x[subset] - np.median(x[subset])))
    good = (dx > max(1e-6, 0.25 * spread)) & (y[j] > y[i])
    if not good.any():
        return None
    slopes = (y[j] - y[i])[good] / dx[good]
    offsets = y[i[good]] - slopes * x[i[good]]
    # Bounded consensus score with a modest preference for closer surfaces.
    sample = order[np.linspace(0, len(x) - 1, min(192, len(x)), dtype=int)]
    residual = slopes[:, None] * x[sample] + offsets[:, None] - y[sample]
    cost = np.minimum(np.abs(residual) / y[sample], 0.35)
    best = np.argmin(cost @ np.clip(y[sample] / np.median(y), 0.5, 3.))
    a, b = slopes[best], offsets[best]
    # Relative inverse-depth errors downweight gross geometric mismatches.
    for _ in range(2):
        keep = np.abs(a * x + b - y) <= 0.25 * y
        if keep.sum() < max(minimum, len(x) * 0.45):
            return None
        design = np.column_stack((x[keep], np.ones(keep.sum())))
        ab, _, rank, _ = np.linalg.lstsq(design, y[keep], rcond=None)
        if rank != 2:
            return None
        # A single fronto-parallel wall can dominate the least-squares update
        # and invert the slope. Retain the positive consensus hypothesis then.
        if ab[0] <= 0:
            break
        a, b = ab
    if a <= 0 or not np.isfinite([a, b]).all():
        return None
    return a, b, int(keep.sum())


class Projection:
    """Load the same calibration as ORB and precompute undistorted camera rays."""

    def __init__(self, settings, stride=6):
        cfg = cv2.FileStorage(settings, cv2.FILE_STORAGE_READ)
        if not cfg.isOpened():
            raise ValueError("Cannot read camera settings: " + settings)
        def value(key):
            return cfg.getNode("Camera." + key).real()
        self.shape = (int(value("height")), int(value("width")))
        self.k = np.array([[value("fx"), 0, value("cx")],
                           [0, value("fy"), value("cy")], [0., 0., 1.]])
        self.dist = np.array([value(k) for k in ("k1", "k2", "p1", "p2")])
        cfg.release()
        if min(self.shape) <= 0 or stride < 1 or min(self.k[0, 0], self.k[1, 1]) <= 0:
            raise ValueError("Invalid camera calibration or stride")
        self.stride = stride
        v, u = np.mgrid[0:self.shape[0]:stride, 0:self.shape[1]:stride]
        pixels = np.stack((u, v), axis=-1).astype(np.float32).reshape(-1, 1, 2)
        xy = cv2.undistortPoints(pixels, self.k, self.dist).reshape(-1, 2)
        self.rays = np.column_stack((np.ones(len(xy), np.float32), -xy))

    def project(self, camera_points):
        points = np.asarray(camera_points)
        points = points[np.isfinite(points).all(axis=1) & (points[:, 0] > 0.15)]
        if not len(points):
            return np.empty((0, 3))
        optical = points[:, [1, 2, 0]] * [-1., -1., 1.]
        uv = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.dist)[0]
        u, v = np.rint(uv.reshape(-1, 2)).T
        h, w = self.shape
        valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        uvz = np.column_stack((u[valid], v[valid], optical[valid, 2]))
        uvz = uvz[np.argsort(uvz[:, 2])]
        # At an occlusion boundary only the closest surface is visible.
        _, first = np.unique(uvz[:, 1] * w + uvz[:, 0], return_index=True)
        return uvz[first]

    def dense(self, image, camera_points, max_depth=5.5):
        if image.shape != self.shape:
            raise ValueError("Image shape does not match ORB camera calibration")
        u, v, z = self.project(camera_points).T
        raw = image[v.astype(int), u.astype(int)]
        fit = fit_inverse(raw, z)
        if fit is None:
            return None
        a, b, count = fit
        # Use local geometric support. Across an occlusion the network may
        # interpolate a wall of points between a foreground edge and the room.
        # Propagate the inverse-depth residual of the nearest sparse anchor
        # only over a short distance and never across a large depth jump.
        small = image[::self.stride, ::self.stride]
        anchor = np.full(small.shape, -1, np.int32)
        valid = np.isfinite(raw) & (z >= 0.2) & (z <= 15)
        cols = np.minimum(np.rint(u / self.stride).astype(int), small.shape[1] - 1)
        rows = np.minimum(np.rint(v / self.stride).astype(int), small.shape[0] - 1)
        anchor[rows[valid], cols[valid]] = np.flatnonzero(valid)
        sites = anchor >= 0
        if sites.sum() < 12:
            return None
        dist, labels = cv2.distanceTransformWithLabels(
            (~sites).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
        lookup = np.zeros(int(labels.max()) + 1, np.int32)
        lookup[labels[sites]] = anchor[sites]
        near = lookup[labels.ravel()]
        base = 1. / z[near]
        predicted = a * small.ravel() + b
        inv = predicted + (base - (a * raw[near] + b))
        keep = ((dist.ravel() * self.stride <= 52) & (np.abs(inv - base) <= 0.12 * base)
                & np.isfinite(inv) & (inv >= 1. / max_depth) & (inv <= 1. / 0.20))
        if keep.sum() < 12:
            return None
        return self.rays[keep] / inv[keep, None], count


class LocalMap:
    """Remember verified static surfaces briefly as they leave a monocular field of view."""

    def __init__(self, horizon=7., cell=.1):
        self.horizon = horizon
        self.cell = cell
        self.history = deque(maxlen=36)

    def integrate(self, stamp, dense, sparse):
        if self.history and stamp < self.history[-1][0]:
            self.history.clear()
        while self.history and stamp - self.history[0][0] > self.horizon:
            self.history.popleft()
        if not self.history or stamp - self.history[-1][0] >= .2:
            # Only retain cells supported by multiple tracked features.
            supported = self.voxels(sparse, minimum=2)
            self.history.append((stamp, supported))
        return self.voxels(np.concatenate([dense] + [p for _, p in self.history]))

    def voxels(self, xyz, minimum=1):
        cells = np.floor(xyz / self.cell).astype(np.int32)
        # Unique rows via fixed-width keys avoids sorting each column in Python.
        keys = np.ascontiguousarray(cells).view(np.dtype((np.void, 12))).ravel()
        _, index, count = np.unique(keys, return_index=True, return_counts=True)
        return xyz[index[count >= minimum]]
