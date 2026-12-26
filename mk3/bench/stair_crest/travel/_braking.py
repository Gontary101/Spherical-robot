"""Late response changes only the predicted rear lever arm and clearance test."""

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


class Timing(unittest.TestCase):
    def setUp(self):
        self.mem = np.zeros(114)
        self.s = np.zeros(19)
        self.p = np.load("tables/cma1.npy")[2]
        self.u = np.zeros(4)
        self.x = np.arange(8) * 0.320 + 0.68
        self.h = np.arange(8) * 0.1286

    def test_lever_at_end_of_stopping_distance(self):
        s, m = self.s, self.mem
        m[:4] = [1, 7, 2, 2]
        s[6], s[7], s[13], s[15], s[3] = 0.56, -0.8, 3.42, 3.18, 0.5
        a = c.STOW - s[13] - s[6]
        v = s[3] + c.PX * math.sin(s[6]) * s[7] - c.L * math.sin(a) * (s[15] + s[7])
        braking = -c.L * math.sin(a) * 60.0 / 0.14 * 0.63

        def lever(t):
            return c.L * math.cos(a - t * (s[15] + s[7]))

        self.assertGreater(lever(0.012), 0.10)
        self.assertLess(lever(0.012 + v / (2 * braking)), 0.10)
        self.assertIs(b._allowance(s, m, 7, self.p), self.p)
        m[39] = 1.0
        orig = self.p.copy()
        changed = b._allowance(s, m, 7, self.p)
        np.testing.assert_array_equal(self.p, orig)
        orig[4 * c.NK + 41] += 0.004 * v
        np.testing.assert_allclose(changed, orig)
        for k, val in ((1, 6), (3, 0), (12, 1)):
            temp = m.copy()
            temp[k] = val
            self.assertIs(b._allowance(s, temp, 7, self.p), self.p)
        s[3] = -1.5
        self.assertIs(b._allowance(s, m, 7, self.p), self.p)

    def test_latch_and_retreat(self):
        s, m = self.s, self.mem
        m[1] = 2.0
        s[12], s[14] = 3.0, -1.0
        m[79] = 0.14 * s[14]
        m[80] = m[112] = -30.0
        with patch.object(b, "control", lambda *args: None):
            b.control_climb(s, self.p, m, self.x, self.h, 7, 35.3, 0.002, self.u)
            self.assertEqual(m[39], 1.0)
            m[1], m[32], m[33], m[38] = 7.0, 1.0, 0.0, 4.01
            with patch.object(b, "control_back", lambda *args: None):
                b.control_climb(s, self.p, m, self.x, self.h, 7, 35.3, 0.002, self.u)
                self.assertEqual(m[32], 0.0)
                self.assertEqual(m[39], 0.0)


if __name__ == "__main__":
    unittest.main()
