import math
import unittest

import numpy as np

from oafd.control import PathPD, Watchdog, fresh, legacy_rc, to_rc
from oafd.geometry import rotation


class ControllerTest(unittest.TestCase):
    def test_dropped_command_stops(self):
        driver = Watchdog(.25)
        self.assertEqual(driver.sample(10.), (0, 0, 0, 0))
        driver.update(10., (0, 20, 0, 0))
        samples = [driver.sample(10. + i / 20.) for i in range(60)]
        self.assertEqual(samples[1], (0, 20, 0, 0))
        self.assertTrue(all(x == (0, 0, 0, 0) for x in samples[6:]))
        driver.update(20., (0, 20, 0, 0))
        self.assertEqual(driver.sample(19.), (0, 0, 0, 0))
        self.assertFalse(fresh(1., 2., .5))

    def test_rc_conventions_and_limits(self):
        self.assertEqual(to_rc((.25, .1, -.1), math.pi / 12), (-10, 25, -10, -15))
        self.assertEqual(to_rc((1., 2., 3.), -4.), (-30, 30, 30, 30))
        self.assertEqual(to_rc((np.nan, 2., 3.), -4.), (0, 0, 0, 0))
        self.assertEqual(legacy_rc("rc 0 50 -20 -100"), (0, 30, -20, -30))
        for msg in ("rc", "takeoff", "land 1", "rc 0 1 2 nan", "go 10 0 0 20"):
            with self.assertRaises(ValueError):
                legacy_rc(msg)

    def test_master_pd_and_rc_channels(self):
        pd = PathPD()
        position = np.zeros(3)
        path = np.linspace([0., 0., 0.], [.2, .1, -.2], 11)
        v, yaw = pd.command(position, np.eye(3), path)
        # master idPD.PD at 20 Hz, alpha=100 cm/m. D is a per-tick difference.
        self.assertEqual(to_rc(v, yaw), (-9, 19, -19, -5))
        np.testing.assert_allclose(pd.derivative, [.348, .174, -.348, .12])
        v, yaw = pd.command(position, np.eye(3), path)
        self.assertEqual(to_rc(v, yaw), (-3, 6, -6, -1))
        pd.reset()
        np.testing.assert_array_equal(pd.previous, np.zeros(4))

    def test_master_long_path_and_yaw_use_different_points(self):
        pd = PathPD()
        path = np.linspace([.1, 0., 0.], [0., 1., 0.], 12)
        v, yaw = pd.command(np.zeros(3), np.eye(3), path)
        self.assertEqual(to_rc(v, yaw), (0, 9, 0, -15))
        pd.reset()
        rot = rotation([0, 0, math.sqrt(.5), math.sqrt(.5)])
        v, yaw = pd.command(np.zeros(3), rot, path)
        self.assertEqual(to_rc(v, yaw), (9, 0, 0, 0))

    def test_bad_path_and_limits(self):
        pd = PathPD()
        for bad in (np.empty((0, 3)), np.array([[np.nan, 0., 0.]])):
            with self.assertRaises(ValueError):
                pd.command(np.zeros(3), np.eye(3), bad)
        v, yaw = pd.command(np.zeros(3), np.eye(3), np.array([[2., 2., -2.]]))
        self.assertEqual(to_rc(v, yaw), (-30, 30, -30, -15))


if __name__ == "__main__":
    unittest.main()
