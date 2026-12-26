"""Regression tests for the branch screen and its simulation-only torque scale."""
import unittest

import numpy as np

import audit_route_power as route
import branch_power as branch
import supply
import wiring
from audit_power import spec


class Branch(unittest.TestCase):
    def test_runs_and_integral(self):
        currents = np.array([21., 21., 20., 31.])
        p = branch.pulse(currents, .002)
        self.assertEqual(p["excursions"], 2)
        self.assertEqual(p["longest_ms"], 4.)
        self.assertAlmostEqual(p["largest_excursion_A2s"], 31**2 * .002)
        self.assertAlmostEqual(p["total_A2s"], (2 * 21**2 + 20**2 + 31**2) * .002)
        self.assertLess(p["rise_14_K"], p["rise_16_K"])
        self.assertEqual(branch.pulse(np.array([20.]), .002)["rise_14_K"], 0.)
        self.assertAlmostEqual(branch.copper_rise(4.6674, 14), .00667, places=4)

    def test_envelope(self):
        rng = np.random.default_rng(42)
        u = rng.uniform(-120., 120., (1000, 4))
        w = rng.uniform(0., 15., (1000, 4))
        for packs in (1, 2):
            s = branch.envelope(u, w, spec.RS04, packs, extra_driver_w=5., extra_bus_w=10.)
            self.assertTrue(((s > 0) & (s <= 1)).all())
            clipped = s[:, None] * u
            p = supply.copper(clipped, spec.RS04) + np.abs(clipped) * w
            self.assertLessEqual((p + 3 + 5).max(), 20 * 34.5 + 1.e-9)
            demand = p.sum(axis=1) + supply.auxiliary()[0] + 30
            self.assertLessEqual(demand.max(), 34.5 * (50 if packs == 1 else 80 / 1.2) + 1.e-9)
            self.assertLessEqual(np.abs(clipped).max(), (80 if packs == 1 else 120) + 1.e-9)
            self.assertTrue((branch.envelope(u, w, spec.RS04, packs) >= s).all())

    def test_limit_known_points(self):
        self.assertEqual(wiring.MOTOR_PEAK_A, 20)
        self.assertEqual(branch.envelope([0]*4, [1]*4, spec.RS04), 1.)
        s = branch.envelope([120, 120, 80, 80], [1, 1, 0, 0], spec.RS04)
        self.assertAlmostEqual(s * 120, 103.54242, places=4)
        self.assertEqual(branch.envelope([80]*4, [1, 1, 0, 0], spec.RS04, 1), 1.)
        self.assertAlmostEqual(branch.envelope([90, 0, 0, 0], [0]*4, spec.RS04, 1), 80/90)

    def test_invalid_budget(self):
        with self.assertRaises(ValueError):
            branch.envelope([20]*4, [1]*4, spec.RS04, extra_driver_w=800)
        for w in ([1]*3, [-1]*4, [float("nan")]*4):
            with self.assertRaises(ValueError):
                branch.envelope([20]*4, w, spec.RS04)


class Route(unittest.TestCase):
    def test_relative_angle_ignores_chassis_and_quaternion_sign(self):
        phi = np.linspace(0, .4, 20)
        c, s = np.cos(phi), np.sin(phi)
        zero = np.zeros_like(c)
        base = np.column_stack((c, s, zero, zero))
        q = np.linspace(0., 4., len(phi))
        a, b = np.cos(q/2), np.sin(q/2)
        joint = np.column_stack((c*a, s*a, c*b, s*b))
        joint[5:] *= -1.
        np.testing.assert_allclose(route.angle(base, joint), q, atol=1.e-10)

    def test_estimate_rear_sign_and_selection(self):
        t = np.arange(10)/60
        q = np.zeros((10, 7))
        q[:, 3] = 1.
        bodies = {k: q.copy() for k in ("base", "wheelL", "wheelR", "armF", "armR")}
        bodies["armR"][:, 3] = np.cos(t)
        bodies["armR"][:, 5] = -np.sin(t)
        rec = dict(t=t, tau=[[0, 0, 0, 10]] * 10, bodies=bodies, hz=60)
        d = route.shot(rec, t[2], .05)
        self.assertEqual(d["samples"], 3)
        self.assertEqual(d["peak_axis"], "armR")
        self.assertAlmostEqual(d["aggregate_estimate_W"], supply.auxiliary()[0] + 20 + .24 * (10/2.1)**2)
        with self.assertRaises(ValueError):
            route.shot(rec, 0., .05)


if __name__ == "__main__":
    unittest.main()
