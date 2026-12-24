"""Invariants of the experimental controller, independent of drive performance."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import probe_free_roll as probe
from free_roll import FreeRoll, R, Q0, SPAN, projection


class FreeRollTests(unittest.TestCase):
    def setUp(self):
        self.r = probe.model.Robot(probe.model.build_xml())
        self.before = self.r.d.qpos.copy()
        self.c = FreeRoll(self.r)

    def test_design_keeps_state(self):
        np.testing.assert_array_equal(self.before, self.r.d.qpos)
        self.assertLess(self.c.poles.real.max(), 0)
        self.assertGreater(Q0-SPAN, probe.arms.WAIT_OUT)

    def test_no_slip_and_pitch_reaction(self):
        p = projection(self.r)
        for w in ("wheelL", "wheelR"):
            np.testing.assert_allclose(p[self.r.jv[w]] + p[4], p[0]/R)

    def test_trim_equilibrium(self):
        # Fresh projection at the interpolated split. Includes the pitch reaction
        # of the drive torques, while rolling resistance acts on absolute spin.
        for a, deg in ((-.20, 0), (0., 0), (.08, 0), (.21, -14), (-.42, 14), (.18, -12)):
            pitch = np.deg2rad(deg)
            split, u = self.c.trim(2., a, pitch)
            r = self.r
            p = projection(r)
            r.d.qpos[3:7] = [np.cos(pitch/2), 0., np.sin(pitch/2), 0.]
            for joint, sign in (("armF", 1), ("armR", -1)):
                r.d.qpos[r.jq[joint]] = Q0+sign*split
            probe.mj.mj_forward(r.m, r.d)
            m = np.empty((r.m.nv, r.m.nv))
            probe.mj.mj_fullM(r.m, r.d, m)
            lhs = p.T @ (m @ p[:, 0]*a + r.d.qfrc_bias)
            np.testing.assert_allclose(lhs, [(u[0]-self.c.drag)/R, -u[0], u[1], u[2]], atol=1e-4)

    def test_infeasible_motion_rejected(self):
        with self.assertRaises(ValueError):
            self.c.trim(2., .7)

    def test_pivot_and_yaw_crossings(self):
        for t in (-1., 0., 1., 5.):
            self.assertEqual(probe.ramp(t, 0.), (0., 0.))
        with self.assertRaises(ValueError):
            probe.ramp(1., 1.)
        for start in (-3.13, 0., 3.13):
            for target in (-9.8, -3.2, 0., 3.2, 9.8):
                path = np.linspace(start, start + target, 5000)
                yaw = np.arctan2(np.sin(path), np.cos(path))
                self.assertAlmostEqual(probe.yaw_advance(yaw), target)
                # The same heading after an extra revolution must fail.
                self.assertGreater(abs(probe.yaw_advance(yaw) - target - 2*np.pi), .05)

    def test_servo_uses_rate_across_yaw_wrap(self):
        s = self.r.state()
        other = FreeRoll(self.r)
        for t in np.linspace(3., 3.3, 250):
            a = self.c.step(dict(s, yaw=t), 0., 0., .45)
            b = other.step(dict(s, yaw=t - 2*np.pi), 0., 0., .45)
            np.testing.assert_array_equal(a, b)

    def test_ramp_derivative(self):
        for t in (0., 1., 2., 4., 7., 8., 9.):
            left, right = (probe.ramp(x, 7.)[0] for x in (t-1e-5, t+1e-5))
            self.assertAlmostEqual((right-left)/2e-5, probe.ramp(t, 7.)[1], places=5)


if __name__ == "__main__":
    unittest.main()
