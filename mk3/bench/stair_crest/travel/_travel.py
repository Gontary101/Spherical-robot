"""Run inside the generated directory, in a fresh interpreter, without a rollout."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll
import ctl as c
import ctlb as b


class TravelPhysics(unittest.TestCase):
    def setUp(self):
        self.x = np.r_[0.0, 1.0 + 0.32 * np.arange(7)]
        self.h = 0.1286 * np.arange(8)
        self.s = np.zeros(19)
        self.m = np.zeros(114)
        self.radius = c.R - c.SINK


    def test_intermediate_stop_budget(self):
        # The crossing keeps its support impulse until the rear lifts
        # and the angular stopping distance consumes the spare travel.
        m, s = self.m, self.s
        m[:4] = [1, 5, 2, 0]
        s[6], s[14] = 0.9, 2.0

        def command(remaining):
            s[12] = c.QMAX - 0.008 * s[14] - 0.002 - remaining
            tau = np.array([3.0, 4.0, 18.0, -6.0])
            b._limit_joint(s, c.SEEDU, m, 7, tau)
            np.testing.assert_array_equal(tau[[0, 1, 3]], [3.0, 4.0, -6.0])
            return tau[2]

        # At 2 rad/s and 80 rad/s^2 it takes 0.025 rad to stop.
        self.assertEqual(command(0.026), 18.0)
        brake = command(0.022)
        gravity = -c.G * c.ARM_G * math.cos(c.STOW - s[12] + s[6])
        self.assertAlmostEqual((gravity - brake) * 0.022, 0.5 * 0.14 * 2.0**2)
        self.assertEqual(command(0.0), -80.0)
        m[3] = 2
        self.assertEqual(command(0.022), 18.0)
        m[0], m[30] = 0, 0.3
        self.assertAlmostEqual(command(0.022), brake)
        s[14] = -1.0
        self.assertEqual(command(0.022), 18.0)

    def test_inflight_front_torque(self):
        # The previous three positive motor requests will keep accelerating
        # the detached forearm. The coasting predictor alone misses this.
        m, s = self.m, self.s
        m[:4] = [1, 2, 2, 0]
        s[6], s[12], s[14] = 0.9, c.QMAX - 0.0117, 0.50
        gravity = -c.G * c.ARM_G * math.cos(c.STOW - s[12] + s[6])
        h, inertia, decel = 0.002, 0.14, 40.0 / 0.14

        def command(three):
            m[112:114] = three[:2]
            tau = np.array([3.0, 4.0, 24.0, -6.0])
            b._limit_joint(s, c.SEEDU, m, 7, tau)
            self.assertEqual(tau[2], 24.0)
            b._pending(s, m, 7, h, three[2], tau)
            np.testing.assert_array_equal(tau[[0, 1, 3]], [3.0, 4.0, -6.0])
            return tau[2]

        self.assertEqual(command([gravity] * 3), 24.0)
        for history, lag in [([10., 20., 14.], 3), ([-80., 28., 24.], 2)]:
            torque = command(history)
            np.testing.assert_array_equal(m[112:114], history[1:])
            self.assertLess(torque, 24.0)
            self.assertGreater(torque, -80.0)
            q, w = s[12], s[14]
            for u in history[-lag:] + [torque]:
                new = w + h * (u - gravity) / inertia
                q += h * (w + new) / 2.0
                w = new
            self.assertAlmostEqual(q + w**2 / (2 * decel), c.QMAX - 0.002)
        m[3] = 2
        self.assertEqual(command([20.0] * 3), 24.0)
        # During the last crossing this memory holds the slip detector.
        m[1] = 7
        m[112:114] = [0.7, 8.0]
        b._pending(s, m, 7, h, 22.0, np.zeros(4))
        np.testing.assert_array_equal(m[112:114], [0.7, 8.0])

    def test_rear_search_stop(self):
        m, s = self.m, self.s
        m[:4] = [0, 4, 2, 1]
        s[6], s[13], s[15] = 0.6, c.QMAX - 0.015, 0.5
        tau = np.array([0.0, 0.0, -1.0, 20.0])
        b._limit_joint(s, c.SEEDU, m, 7, tau)
        gravity = -c.G * c.ARM_G * math.cos(c.STOW - s[13] - s[6])
        self.assertAlmostEqual(tau[3], gravity - 18.0 * s[15])
        m[3], tau[3] = 2, 20.0
        b._limit_joint(s, c.SEEDU, m, 7, tau)
        self.assertEqual(tau[3], 20.0)

if __name__ == "__main__":
    unittest.main()
