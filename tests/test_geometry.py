import math
from pathlib import Path
import unittest

import numpy as np

from oafd.geometry import LocalMap, Projection, fit_inverse, pitch_matrix, quaternion, rotation
from oafd.scale import Alignment, TakeoffScale


class ScaleTest(unittest.TestCase):
    def test_airborne_after_late_tracking_with_noise_and_glitch(self):
        estimator = TakeoffScale()
        for i in range(16):
            t = i * 0.1
            height = 0.53 + i * 0.035
            estimator.range(t + 0.02, height + (1.45 if i == 6 else math.sin(i) * .008))
            result = estimator.observe("map4", t, (height - .53) / 2.8, i == 15)
            if i < 15:
                self.assertIsNone(result)
        self.assertAlmostEqual(result.metres_per_unit, 2.8, delta=0.06)
        self.assertAlmostEqual(result.offset_z, .53, delta=0.01)
        self.assertEqual(result.inliers, 15)
        estimator.range(2., 0.8)
        self.assertIs(result, estimator.observe("map4", 2., 20., True))
        self.assertIsNone(estimator.observe("map5", 3., 20., True))
        self.assertEqual(len(estimator.samples), 0)

    def test_stale_hover_invalid_and_duplicate_tof(self):
        for lag, height in [(1., None), (0., .65), (0., float("nan")), (0., 9.)]:
            estimator = TakeoffScale()
            for i in range(20):
                t = i / 20.
                estimator.range(t - lag, t if height is None else height)
                self.assertIsNone(estimator.observe("test", t, t, True))
        estimator = TakeoffScale()
        estimator.range(1., .3)
        for i in range(10):
            self.assertIsNone(estimator.observe("test", 1. + i / 200., i, True))
        self.assertEqual(len(estimator.samples), 1)

    def test_robust_to_wrapper_units(self):
        for factor in (1., 6., .005, 60.):
            estimator = TakeoffScale()
            for i in range(12):
                t = i / 10.
                estimator.range(t, .3 + t / 2)
                result = estimator.observe("map", t, t * factor, i == 11)
            self.assertAlmostEqual(result.metres_per_unit * factor, .5)
            self.assertAlmostEqual(result.offset_z, .3)

    def test_same_transform_for_odometry_and_cloud(self):
        m = Alignment(3., .5, 8, .01)
        level = pitch_matrix(.198)
        p = np.array([1., .5, .1])
        cloud = np.array([[1.5, .5, .1], [1.2, .2, -.05]])
        np.testing.assert_allclose(m.world(cloud, level) - m.world(p, level),
                                   3 * (cloud - p) @ level.T)
        np.testing.assert_allclose(rotation(quaternion(level)), level, atol=1e-8)


class DepthTest(unittest.TestCase):
    def test_static_observations_expire_and_reset(self):
        grid = LocalMap(horizon=1.)
        sparse = np.array([[1., .1, .1], [1.01, .12, .1], [4., .5, .6]])
        empty = np.empty((0, 3))
        grid.integrate(1., empty, sparse)
        self.assertEqual(len(grid.integrate(1.6, empty, empty)), 1)
        self.assertEqual(len(grid.integrate(2.1, empty, empty)), 0)
        grid.integrate(3., empty, sparse)
        self.assertEqual(len(grid.integrate(.1, empty, empty)), 0)

    def test_shift_scale_and_outliers(self):
        z = np.linspace(.5, 5., 100)
        x = 100 / z + 17
        x[::9] = 1000.
        z[1::12] = -1
        x[2] = np.nan
        a, b, n = fit_inverse(x, z)
        self.assertAlmostEqual(a, .01, places=6)
        self.assertAlmostEqual(b, -.17, places=6)
        self.assertGreater(n, 70)

    def test_bad_matches_rejected(self):
        self.assertIsNone(fit_inverse([], []))
        self.assertIsNone(fit_inverse(np.ones(30), np.linspace(1, 3, 30)))
        self.assertIsNone(fit_inverse(np.arange(30), -np.ones(30)))
        self.assertIsNone(fit_inverse(np.arange(30), np.arange(30) + 1))

    def test_foreground_survives_dominant_wall(self):
        # 75% of tracked features come from one wall, with noisy predictions.
        # A fit to the wall alone can give the foreground the wall's depth.
        rng = np.random.RandomState(12)
        z = np.repeat([3.8, 1.4, 5.8], [600, 120, 80])
        x = (1 / z + .05) * 1000 + rng.normal(0, 22, len(z))
        a, b, n = fit_inverse(x, z)
        self.assertGreater(n, 650)
        self.assertAlmostEqual(1. / (a * 765 + b), 1.4, delta=.08)
        self.assertAlmostEqual(1. / (a * 313 + b), 3.8, delta=.1)

    def test_projection_and_depth(self):
        settings = str(Path(__file__).resolve().parents[1] / "config/tello.yaml")
        cam = Projection(settings, 8)
        uvz = cam.project([[-1, 0, 0], [2, 0, 0], [1, 0, 0], [1, np.nan, 0]])
        np.testing.assert_allclose(uvz, [[486, 337, 1]])
        rays = cam.rays[::70]
        z = np.linspace(.7, 4., len(rays))
        points = rays * z[:, None]
        u, v, depth = cam.project(points).T
        image = np.zeros(cam.shape, np.float32)
        image[v.astype(int), u.astype(int)] = 100. / depth + 8.
        copy = image.copy()
        dense, n = cam.dense(image, points)
        self.assertGreater(n, 100)
        np.testing.assert_array_equal(image, copy)
        np.testing.assert_allclose(dense, points, rtol=1e-4, atol=1e-4)
        self.assertIsNone(cam.dense(image, np.empty((0, 3))))
        with self.assertRaises(ValueError):
            cam.dense(np.zeros((5, 5)), points)


if __name__ == "__main__":
    unittest.main()
