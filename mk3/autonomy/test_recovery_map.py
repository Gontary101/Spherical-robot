"""Simulated stereo returns at cold start with the mast stowed. No hardware evidence."""
import unittest
import numpy as np
from perception import ElevationMap


class MastDown(unittest.TestCase):
    def test_depth_without_lidar(self):
        m = ElevationMap(np.zeros(2))
        points = np.array([[x, y, -.315] for x in np.arange(.8, 1.4, .02) for y in np.arange(-.1, .1, .02)])
        for k in range(3):
            m.update(.1 * k, np.array([0., 0., .315]), np.eye(3), np.array([0., 0., .4]),
                     np.empty((0,3)), points, stands=False)
        self.assertTrue(np.isfinite(m.h).any())
        self.assertTrue(np.isnan(m.h[m.idx(0., 0.)]))


if __name__ == "__main__":
    unittest.main()
