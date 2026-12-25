"""Analytical checks of the active travel controller, in an isolated bench."""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll  # noqa: F401,I001 - installs the isolated model path
import ctl as c
import ctlb as b


class Transfer(unittest.TestCase):
    def setUp(self):
        self.m = np.zeros(114)
        self.s = np.zeros(19)
        self.x = np.zeros(8)
        self.h = 0.1286 * np.arange(8)
        self.table = np.load("tables/cma1.npy")[2]
        self.dt = 0.002
        self.mass = 35.3
        m, s = self.m, self.s
        m[:4] = [1, 7, 2, 2]
        m[14] = 0.52
        self.ca = math.cos(m[14])
        s[3], s[5], s[6] = 0.6, 0.6 * math.tan(m[14]), 0.56
        s[12:18] = [4.14, 3.32, 0.0, 1.1, 2.1, 2.0]
        ar = c.STOW - s[13] - s[6]
        self.jf = c.L * math.cos(c.STOW - s[12] + s[6])
        self.jr = c.L * math.cos(ar)
        self.px = c.PX * math.cos(s[6])
        self.closing = s[3] - c.L * math.sin(ar) * s[15]
        stop = 0.008 * self.closing + 0.5 * self.closing**2 / (
            -c.L * math.sin(ar) * 60 / 0.14 * 0.63
        )
        self.rest = stop + c.TR + self.table[4 * c.NK + 41] - self.px - self.jr
        self.p = 0.27215 * (s[16] + s[17])
        self.weight = self.mass * c.G

    def request(self, time=0.04, traction=0.0, planted=True, front=30.0):
        s, m = self.s, self.m
        self.x[6] = self.rest + time * self.closing
        m[113] = self.p + 0.012 * (c.R - c.SINK) * traction
        tau = np.array([5.0, -1.0, front, 18.0])
        loss = 2.0 + 0.02 * (s[16] + s[17])
        b._load_wheels(
            s, m, 7, self.x, self.table, self.mass, tau, self.dt, loss, planted
        )
        np.testing.assert_array_equal(tau[:2], [5.0, -1.0])
        ff = (front - tau[2]) / self.jf
        fr = (18.0 - tau[3]) / self.jr
        # Removing the same vertical moments should leave zero net pitch impulse.
        self.assertAlmostEqual((self.px + self.jf) * ff, (self.px + self.jr) * fr)
        return ff + fr

    def test_inertia_and_filter(self):
        self.assertEqual(self.request(traction=-50.0, planted=False), 0.0)
        self.assertEqual(self.m[113], self.p)
        self.request(traction=50.0)
        self.assertAlmostEqual(self.m[113] - self.p, 0.010 * (c.R - c.SINK) * 50.0)
        before = self.m.copy()
        b._pending(self.s, self.m, 7, self.dt, 18.0, np.zeros(4))
        np.testing.assert_array_equal(self.m, before)

    def test_closure_and_timing(self):
        full = self.request()
        self.assertAlmostEqual(0.5 * full * self.ca * 0.04**2 / self.mass, c.SINK)
        for t, gain in [
            (0.1, 0),
            (0.06, 0.5),
            (0.04, 1),
            (0.02, 1),
            (0.01, 0.5),
            (-0.01, 0),
        ]:
            self.assertAlmostEqual(self.request(time=t), gain * full)
        for vn, fraction in [(0.1, 1.0), (-0.03125, 0.5), (-0.0625, 0.0), (-0.08, 0.0)]:
            self.m[112] = vn
            self.s[5] = (vn + math.sin(self.m[14]) * self.s[3]) / self.ca
            self.assertAlmostEqual(self.request(), full * fraction)

    def test_filtered_slip_and_traction(self):
        full = self.request()
        for slip, factor in [
            (0.0, 1),
            (0.13, 1),
            (0.165, 0.625),
            (0.20, 0.25),
            (0.4, 0.25),
        ]:
            self.m[75] = slip
            target = 0.60 * 0.1 * self.weight * factor / self.ca
            self.assertAlmostEqual(self.request(traction=0.5 * target), full)
            self.assertAlmostEqual(self.request(traction=1.5 * target), 0.5 * full)
            self.assertAlmostEqual(self.request(traction=2.2 * target), 0.0)

    def test_front_reserve_and_phase(self):
        gravity = -c.G * c.ARM_G * self.jf / c.L
        self.assertEqual(self.request(front=gravity - 0.5), 0.0)
        self.assertAlmostEqual(self.request(front=gravity), 0.0)
        # One Nm of available effort. Split the corresponding load by arm moment.
        self.assertAlmostEqual(
            self.request(front=gravity + 1),
            (1 + (self.px + self.jf) / (self.px + self.jr)) / self.jf,
        )
        for slot, val in [(0, 0), (1, 6), (2, 1), (3, 0), (12, 1), (32, 1)]:
            save = self.m.copy()
            self.m[slot] = val
            self.assertEqual(self.request(), 0.0)
            self.m[:] = save
        self.s[16] = 0.0
        self.assertEqual(self.request(), 0.0)

    def tick(self):
        # Hold the main controller's phase fixed so the wrapper sees a
        # prescribed, causal sensor history and the previous command.
        with patch.object(b, "control", lambda *args: None):
            b.control_climb(
                self.s,
                self.table,
                self.m,
                self.x,
                self.h,
                7,
                self.mass,
                self.dt,
                np.zeros(4),
            )

    def test_delay_vote_and_veto(self):
        s, m = self.s, self.m
        m[:4] = [0, 2, 0, 0]
        s[12], s[14] = 3.3, -1.0
        g = -c.G * c.ARM_G * math.cos(c.STOW - s[12] + s[6])
        for effort, expected in [(10, 0), (20, 1), (20, 2), (0, -1), (20, -1)]:
            m[80], m[112] = 0.0, 20.0
            m[79] = 0.14 * s[14] - self.dt * (effort - g - 0.15 * s[14] + 0.8)
            self.tick()
            self.assertEqual(m[111], expected)
        s[14] = 0.5
        s[12] = c.QMAX - 0.0117
        m[:4] = [1, 2, 2, 0]
        values = []
        for votes in (-1, 0, 1, 2):
            m[111:114] = [votes, 10.0, 20.0]
            tau = np.array([0.0, 0.0, 24.0, 0.0])
            b._pending(s, m, 7, self.dt, 14.0, tau)
            values.append(tau[2])
        self.assertEqual(values[:3], [values[0]] * 3)
        self.assertLess(values[0], values[3])

    def test_memory_handoff(self):
        s, m = self.s, self.m
        m[111:114] = [-1.0, -14.0, 45.0]
        m[0] = 0

        def enter(*args):
            m[0] = 1

        with patch.object(b, "control", enter):
            b.control_climb(
                s, self.table, m, self.x, self.h, 7, self.mass, self.dt, np.zeros(4)
            )
        self.assertEqual(m[111], 0.0)
        self.assertAlmostEqual(m[112], 0.0)
        self.assertAlmostEqual(m[113], self.p)
        s[16:18] = (s[3] / self.ca + 0.23) / (c.R - c.SINK)
        m[3] = 0
        self.tick()
        self.assertEqual(m[111], self.dt)
        self.assertAlmostEqual(m[112], 0.5)
        s[16:18] = 0
        self.tick()
        self.assertAlmostEqual(m[112], 0.5)


if __name__ == "__main__":
    unittest.main()
