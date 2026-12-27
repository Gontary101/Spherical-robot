"""Numerical and analytic checks of the common-target disk diagnostic."""

import math
import unittest

import numpy as np

import ball_report as gate
import scenarios
import view_audit as va


class Disk(unittest.TestCase):
    def test_symmetric(self):
        for h in (0.0, 0.04, 0.2, 1.5, 2.1, 10.0):
            expected = math.degrees(2 * math.atan(0.5 / (h + 0.1)))
            actual = va.disk_minimum((-0.5, 0), (0.5, 0), (0, h))
            self.assertAlmostEqual(actual, expected, places=10)

    def test_collinear(self):
        self.assertEqual(va.disk_minimum((0.0, 0.0), (1.0, 0.0), (1.3, 0.0)), 0.0)
        self.assertEqual(va.disk_minimum((0.0, 0.0), (1.0, 0.0), (1.3, 0.09)), 0.0)
        self.assertAlmostEqual(
            va.disk_minimum((0.0, 0.0), (1.0, 0.0), (0.5, 0.0), 0.0), 180.0, places=10
        )
        self.assertEqual(va.disk_minimum((1.0, 1.0), (1.0, 1.0), (0.0, 0.0)), 0.0)

    def test_singular(self):
        self.assertEqual(va.disk_minimum((0.0, 0.0), (1.0, 0.0), (0.1, 0.0)), 0.0)
        with self.assertRaises(ValueError):
            va.disk_minimum((0.0, 0.0), (1.0, 0.0), (0.1, 0.0), -0.1)

    def test_constant_magnitude(self):
        # The linear part vanishes when the target disk is concentric
        # with the constant-angle circle.
        self.assertGreater(va.angular_margin(0.5, 0, 0.5, 0.1, math.pi / 4), 0.0)

    def test_invariance(self):
        a, b, p = (0.6, -0.3), (0.8, 0.3), (1.2, 0.0)
        ref = va.disk_minimum(a, b, p)
        self.assertAlmostEqual(va.disk_minimum(b, a, p), ref)
        for k in range(24):
            c, s = math.cos(k), math.sin(k)
            rotated = [(10 + 5 * (x * c - y * s), 20 + 5 * (x * s + y * c)) for x, y in (a, b, p)]
            self.assertAlmostEqual(va.disk_minimum(*rotated, 0.5), ref)

    def test_all_boundary_angles(self):
        # Independent direct angles at 16384 points per disk.
        n = 16384
        t = np.arange(n) * math.tau / n
        unit = np.stack((np.cos(t), np.sin(t)), axis=1)
        radius = 0.1
        for half in (0.15, 0.45, 0.9):
            a, b = (-half, 0.0), (half, 0.0)
            for x in (0.0, half * 0.30, half - 0.11, half + 0.15, 3.0):
                for y in (0.0, 0.01, -0.09, 0.1, 0.11, 0.45, -2.0, 12.0):
                    p = (x, y)
                    exact = va.disk_minimum(a, b, p, radius)
                    self.assertLessEqual(gate.angle_bound(a, b, p, radius), exact + 1.0e-9)
                    grid = unit * radius + p
                    u, v = a - grid, b - grid
                    values = np.arctan2(
                        np.abs(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]), (u * v).sum(axis=1)
                    )
                    measured = math.degrees(float(values.min()))
                    self.assertLessEqual(exact, measured + 1e-8)
                    # Any boundary point is within pi*r/n of the nearest grid
                    # point. Bearing speed per metre is bounded by 1/range.
                    self.assertGreater(min(math.dist(p, z) for z in (a, b)), radius)
                    error = (
                        radius * math.pi / n * sum(1 / (math.dist(p, z) - radius) for z in (a, b))
                    )
                    self.assertLessEqual(measured - exact, math.degrees(error) + 1e-8)

    def test_lens_budget(self):
        a, b, p = (1.0, 0.0), (0.0, 1.0), (0.0, 0.0)
        angle = va.disk_minimum(a, b, p)
        error = va.lens_budget(angle, a, b, p)
        self.assertAlmostEqual(angle - 2.0 * math.degrees(math.asin(error / 0.9)), gate.MIN_ANGLE)
        self.assertIsNone(va.lens_budget(1.0, a, b, p))

    def test_histories(self):
        for name, present, w in scenarios.cases():
            result = va.probe(w)
            if name in ("side view", "coherent physical lookalike"):
                self.assertTrue(result["passes_disk"])
            elif name == "radial approach":
                self.assertFalse(result["passes_disk"])
            else:
                self.assertEqual(result["pair_count"], 0)


if __name__ == "__main__":
    unittest.main()
