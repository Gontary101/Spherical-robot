"""Mechanics of the last-crown reserve and delayed joint guard."""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll  # noqa: F401,I001 - inserts the isolated simulation model
import ctl as c
import ctlb as b


class Guard(unittest.TestCase):
    def setUp(self):
        self.s = np.zeros(19)
        self.m = np.zeros(114)
        self.s[6], self.s[12], self.s[13] = 1.20, 3.8, 2.1
        self.m[:4] = [1, 7, 0, 0]
        self.m[14], self.m[65], self.m[67] = 0.09, 0.10, 3.8
        self.s[16:18] = 0.10 / (c.R - c.SINK)
        self.P = np.load("tables/cma1.npy")[2]
        self.u = np.array([0.5, -0.5, 12.0, -1.0])

    def reserve(self):
        t = self.u.copy()
        b._reserve(self.s, self.m, 7, 35.3, t)
        return t

    def test_drive_with_headroom(self):
        a = 0.09 + (0.03 * 0.25 + c.SR) / c.RE
        error = math.sqrt(0.10**2 + 2 * c.G * c.RE * (1 - math.cos(a))) - 0.10
        effort = 35.3 * (c.R - c.SINK) * (c.G * math.sin(a) + error / 0.12)
        t = self.reserve()
        self.assertAlmostEqual(t[0] + t[1], min(effort, 24.0))
        self.assertAlmostEqual(t[0] - t[1], 1.0)
        self.assertAlmostEqual(t[:3].sum(), self.u[:3].sum())
        self.s[12] = c.STOW
        self.assertAlmostEqual(self.reserve()[2], self.u[2])

    def test_inactive(self):
        for j, value in [
            (0, 0),
            (1, 6),
            (3, 2),
            (12, 1),
            (14, 0.3),
            (67, 0),
            (65, 1.0),
        ]:
            saved = self.m.copy()
            self.m[j] = value
            np.testing.assert_array_equal(self.reserve(), self.u)
            self.m[:] = saved
        for j, value in [(6, 1.36), (7, 5.0), (16, 3.0)]:
            saved = self.s.copy()
            self.s[j] = value
            np.testing.assert_array_equal(self.reserve(), self.u)
            self.s[:] = saved

    def test_rear_clearance(self):
        self.m[3] = 2.0
        self.s[6], self.s[7], self.s[13], self.s[15], self.s[3] = (
            0.58,
            -0.71,
            3.42,
            3.78,
            0.5,
        )
        ar = c.STOW - self.s[13] - self.s[6]
        closing = (
            0.5 + c.PX * math.sin(0.58) * (-0.71) - c.L * math.sin(ar) * (3.78 - 0.71)
        )
        before = self.P.copy()
        adjusted = b._allowance(self.s, self.m, 7, self.P)
        np.testing.assert_array_equal(self.P, before)
        before[4 * c.NK + 41] += 0.004 * closing
        np.testing.assert_allclose(adjusted, before)
        self.s[13] = 3.0
        self.assertIs(b._allowance(self.s, self.m, 7, self.P), self.P)

    def test_terminal_impedance(self):
        for retreat, j, sign in [(0.0, 2, 1.0), (1.0, 3, -1.0)]:
            self.m[12] = retreat
            self.s[10 + j] = c.QMAX - 0.025
            self.s[12 + j] = 1.0
            t = self.u.copy()
            b._travel(self.s, self.m, 7, t)
            g = -c.G * c.ARM_G * math.cos(c.STOW - self.s[10 + j] + sign * self.s[6])
            self.assertAlmostEqual(
                t[j], g + 950.0 * (0.025 - 0.015 - 0.5 * 200.0 * 0.012**2) - 18.0
            )
            t[j] = -90.0
            b._travel(self.s, self.m, 7, t)
            self.assertEqual(t[j], -90.0)

    def test_falling_pivot(self):
        s, m, t = self.s, self.m, self.u.copy()
        m[:4] = [0.0, 2.0, 1.0, 1.0]
        s[6], s[7], s[12], s[14] = 0.0, -2.0, c.STOW, -2.0
        b._descent(s, m, 7, t)
        self.assertAlmostEqual(t[2], -c.G * c.ARM_G + 12.0 * (-2.0 * c.PX + 0.2) / c.L)
        m[3] = 2.0
        t = self.u.copy()
        b._descent(s, m, 7, t)
        np.testing.assert_array_equal(t, self.u)

    def test_extra_delay(self):
        m, s = self.m, self.s
        m[:4] = [0.0, 2.0, 0.0, 0.0]
        s[6] = 0.0
        s[12], s[14] = 3.0, -1.0
        m[79] = 0.14 * s[14]
        m[80] = m[112] = -30.0
        with patch.object(b, "control", lambda *args: None):
            b.control_climb(
                s, self.P, m, np.zeros(8), np.zeros(8), 7, 35.3, 0.002, self.u
            )
        self.assertEqual(m[111], -2.0)
        m[:4] = [1.0, 3.0, 1.0, 0.0]
        m[37:39] = [40.0, 40.0]
        m[112:114] = [0.0, 0.0]
        s[12], s[14] = c.QMAX - 0.012, 0.5
        a = self.u.copy()
        short = m.copy()
        short[111] = -1.0
        b._pending(s, short, 7, 0.002, 0.0, a)
        b._pending(s, m, 7, 0.002, 0.0, self.u)
        self.assertLess(self.u[2], a[2])
        np.testing.assert_array_equal(m[37:39], [40.0, 0.0])


if __name__ == "__main__":
    unittest.main()
