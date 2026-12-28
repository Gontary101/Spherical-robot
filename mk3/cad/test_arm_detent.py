"""Geometry, work, friction, simultaneous peaks and the adverse nominal result."""
from dataclasses import replace
import math
import unittest

import numpy as np

import arm_detent as model
import calc_arm as calc


class Contact(unittest.TestCase):
    def setUp(self):
        self.pin = calc.stow_pin()

    def test_independent_closest_point_by_chamfer_sampling(self):
        # Exhaust the physical edge and its 45-degree transition. This reference
        # knows neither the active contact feature nor the analytic maximizer.
        grid = np.linspace(0, 0.30, 2001)
        for d in calc.A.DET_S:
            q = np.radians(np.linspace(0, 13, 521))
            distance = np.hypot(d*(np.cos(q)-1), self.pin.offset - d*np.sin(q))
            sep = np.maximum(0, distance[:, None] - 3.70 - grid)
            height = np.sqrt(np.maximum(0, 3.0**2 - sep**2))
            expected = np.maximum(0, (height - grid - 1.4).max(1))
            result = model.contact(q, d, self.pin)
            np.testing.assert_allclose(result.lift, expected, rtol=0, atol=1e-8)
            self.assertGreater(result.lift[0], 0)
            self.assertAlmostEqual(result.lift.max(), 1.6)
            self.assertEqual(result.lift[-1], 0.0)

    def test_signed_work_and_friction(self):
        # In the absence of friction, torque is d(spring energy)/dq.
        # Compare derivatives away from separation and feature transitions.
        for d in calc.A.DET_S:
            q = np.radians([0.06, 0.35, 0.62, 1.8, 3.2, 4.5, 6, 8, 9.2, 10.1])
            delta = 1e-8
            def energy(theta):
                u = model.contact(theta, d, self.pin, 0.).lift
                return (57*u + 0.5*23.5*u*u) / 1000
            gradient = (energy(q+delta) - energy(q-delta)) / (2*delta)
            ideal, actual = [model.contact(q, d, self.pin, mu) for mu in (0., 0.12)]
            np.testing.assert_allclose(ideal.hold, gradient, rtol=1e-7, atol=1e-7)
            np.testing.assert_allclose(ideal.opening, ideal.hold)
            np.testing.assert_allclose(ideal.closing, -ideal.hold)
            self.assertTrue((actual.opening >= ideal.hold - 1e-12).all())
            self.assertTrue((actual.closing >= -ideal.hold - 1e-12).all())

    def test_stow_is_not_the_sum_of_independent_extrema(self):
        q = np.radians(np.linspace(0, 13, 65001))
        fake = replace(self.pin, pin_radius=3.7, chamfer=0.)
        together, _, _ = model.pair(q, calc.A.DET_S, fake)
        separately = sum(model.contact(q, d, fake).hold.max() for d in calc.A.DET_S)
        self.assertAlmostEqual(float(together[0]), 0.0)
        self.assertAlmostEqual(float(together.max()), 14.9805, places=3)
        self.assertGreater(separately, float(together.max()) + 0.1)

    def test_profile_and_angular_convergence(self):
        for chamfer, holding, opening in [(0.0,12.8653,16.8196), (0.30,11.4629,14.9862)]:
            pin = replace(self.pin, chamfer=chamfer)
            q = np.radians(np.linspace(0, 13, 65001))
            t0, release, _ = model.pair(q, calc.A.DET_S, pin)
            self.assertAlmostEqual(float(t0[0]), holding, places=3)
            self.assertAlmostEqual(float(release.max()), opening, places=3)
            t1, finer, _ = model.pair(np.radians(np.linspace(0, 13, 130001)), calc.A.DET_S, pin)
            self.assertAlmostEqual(float(t1.max()), float(t0.max()), places=5)
            self.assertAlmostEqual(float(finer.max()), float(release.max()), places=5)

    def test_invalid_or_jammed(self):
        for k, v in (("chamfer", -1.0), ("chamfer", 4.0), ("gap", -1.0), ("gap", 2.0),
                     ("stroke", np.inf), ("start_N", 0), ("end_N", 1), ("offset", 0)):
            with self.assertRaises(ValueError):
                replace(self.pin, **{k:v})
        for q, d, mu in ((-0.1, 64., 0.), (0, 0, 0.), (np.nan, 64., 0.),
                         (0., 64., -1), (0., 76., 1.2)):
            with self.assertRaises(ValueError):
                model.contact(q, d, self.pin, mu)

    def test_fastened_mass_and_no_bump_waiver(self):
        # These are independently reconstructed from the 1261-part assembly.
        for arm, expected in {
            "F": (1.091543852, 0.302592042, 0.110047159),
            "R": (1.095869232, 0.304322193, 0.110731448),
        }.items():
            np.testing.assert_allclose(calc.moving()[arm], expected, rtol=0, atol=1e-8)
        prior = calc.ROWS[:]
        try:
            calc.ROWS.clear()
            h, r, m, first, inertia = calc.detent()
            calc.folding()
            rows = {p: (v, a, sf) for c,p,k,v,a,u,sf,need in calc.ROWS if c != "release"}
            self.assertEqual((m, first, inertia), calc.moving()["R"])
            self.assertAlmostEqual(5 * calc.G * first, 14.92700, places=5)
            self.assertLess(h + 0.8, 5 * calc.G * first)
            self.assertAlmostEqual(rows["stow detent"][0], h, places=7)
            self.assertLess(rows["stow detent"][2], 1)
            self.assertAlmostEqual(rows["stow detent and rest"][2], 1.4456, places=3)
            self.assertGreater(calc.S.RS04["T_rated"] / r, 1.5)
            self.assertFalse(any(k[:2] == ("5 g bump","stow detent") for k in calc.ACCEPTED))
        finally:
            calc.ROWS[:] = prior


if __name__ == "__main__":
    unittest.main()
