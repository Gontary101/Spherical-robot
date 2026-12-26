"""Normal front descent correction respects the landing and approach states."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll  # noqa: F401,I001 - inserts the isolated simulation model
import ctl as c
import ctlb as b


class Descent(unittest.TestCase):
    def setUp(self):
        self.mem = np.zeros(114)
        self.s = np.zeros(19)
        self.mem[:4] = [0.0, 2.0, 1.0, 1.0]
        self.s[7], self.s[14] = -2.0, -1.6

    def request(self, gap, front, late):
        radius = c.R - c.SINK - c.TR - 2 * 0.1286
        angle = math.asin((gap - radius) / c.L)
        self.s[12] = c.STOW - angle
        self.mem[2] = front
        self.mem[39] = late
        u = np.zeros(4)
        b._descent(self.s, self.mem, 7, u)
        return u[2]

    def test_nominal_approach(self):
        self.assertEqual(self.request(0.030, 1, 0), 0.0)
        self.assertEqual(self.request(0.010, 0, 0), 0.0)
        self.assertLess(self.request(0.010, 1, 0), 0.0)
        self.assertEqual(self.request(0.010, 2, 0), 0.0)

    def test_predicted_lag(self):
        self.assertLess(self.request(0.030, 1, 1), 0.0)
        self.assertLess(self.request(0.010, 0, 1), 0.0)
        self.assertEqual(self.request(0.010, 2, 1), 0.0)
        self.assertEqual(self.request(0.036, 1, 1), 0.0)
        self.mem[3] = 2.0
        self.assertEqual(self.request(0.010, 0, 1), 0.0)


if __name__ == "__main__":
    unittest.main()
