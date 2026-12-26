"""Nominal guard projections follow the lag selector and approach speed."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll  # noqa: F401,I001
import ctlb as b


class Projection(unittest.TestCase):
    def command(self, gap, v, votes=0.0, late=0.0):
        s = np.zeros(19)
        m = np.zeros(114)
        m[:4] = [0.0, 2.0, 1.0, 1.0]
        m[111] = votes
        m[39] = late
        angle = math.asin((gap - (b.R - b.SINK - b.TR - 2.0 * 0.1286)) / b.L)
        s[12] = b.STOW - angle
        s[7] = -2.0
        s[14] = s[7] - (v - b.PX * s[7]) / (b.L * math.cos(angle))
        u = np.zeros(4)
        b._descent(s, m, 7, u)
        return u[2]

    def test_guard(self):
        self.assertEqual(self.command(0.014, -0.50), 0.0)
        self.assertEqual(self.command(0.010, -0.50, 2.0), 0.0)
        self.assertLess(self.command(0.010, -0.50), 0.0)
        self.assertLess(self.command(0.010, -0.50, -1.0), 0.0)
        self.assertLess(self.command(0.008, -0.50, 2.0), 0.0)
        self.assertEqual(self.command(0.005, -0.30), 0.0)
        self.assertLess(self.command(0.014, -0.50, -2.0, 1.0), 0.0)


if __name__ == "__main__":
    unittest.main()
