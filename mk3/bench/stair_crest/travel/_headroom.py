"""The last-riser reserve applies when search cannot reach the landing."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll  # noqa: F401,I001
import ctlb as b


class Reach(unittest.TestCase):
    def setUp(self):
        self.s = np.zeros(19)
        self.m = np.zeros(114)
        self.m[:4] = [1, 7, 1, 0]
        self.m[14], self.m[65] = 0.09, 0.10
        self.s[6], self.s[12], self.s[13] = 1.2, 3.8, 2.1
        self.s[16:18] = 0.10 / (b.R - b.SINK)
        self.s[2] = 1.20
        self.low = self.s[2] + b.PX * math.sin(1.2) - b.L * math.cos(1.2)
        self.m[79] = self.low - 0.036
        self.u = np.array([0.5, -0.5, 12.0, -1.0])

    def reserve(self):
        s = self.s.copy()
        m = self.m.copy()
        u = self.u.copy()
        b._reserve(s, m, 7, 35.3, u)
        np.testing.assert_array_equal(s, self.s)
        np.testing.assert_array_equal(m, self.m)
        return u

    def test_geometry(self):
        v = self.reserve()
        self.assertGreater(v[0], self.u[0])
        self.assertAlmostEqual(v[0] - v[1], 1.0)
        self.m[67] = 3.8
        self.m[2] = 0
        np.testing.assert_array_equal(self.reserve(), v)
        self.m[67] = 0
        self.m[2] = 1
        self.s[8] = 0.05
        np.testing.assert_array_equal(self.reserve(), self.u)

    def test_do_not_extend(self):
        for j, k in (
            (79, self.low - 0.034),
            (79, 0.0),
            (2, 2.0),
            (2, 0.0),
            (3, 2.0),
            (12, 1.0),
            (1, 6.0),
        ):
            saved = self.m[j]
            self.m[j] = k
            np.testing.assert_array_equal(self.reserve(), self.u)
            self.m[j] = saved


if __name__ == "__main__":
    unittest.main()
