"""Known solutions for objective strain and the cold displacement-controlled solve."""

import math
import unittest
from unittest.mock import patch

import numpy as np

import calc_drop as D
import calc_ring as R


def one_element():
    # One straight quadratic tetrahedron, edge order from calc_drop.strain.
    t = object.__new__(R.Ring)
    x = np.vstack((np.zeros(3), np.eye(3)))
    edges = [(0, 1), (1, 2), (2, 0), (0, 3), (2, 3), (1, 3)]
    t.X = np.vstack((x, [(x[i] + x[j]) / 2 for i, j in edges]))
    t.D, t.T = D, np.arange(10)[None, :]
    t.sound = np.array([True])
    t.mod = np.array([2400.])
    # Zero Poisson ratio. Prescribe transverse displacements and x on the x=0 face.
    t.c = np.diag([1., 1., 1., .5, .5, .5])
    t.free = 3 * np.flatnonzero(t.X[:, 0])
    t.dof = np.full(30, -1)
    t.dof[t.free] = np.arange(len(t.free))
    return t


def dense_solver(K):
    k = K.toarray()
    return lambda b: np.linalg.solve(k + np.triu(k, 1).T, b)


class Strain(unittest.TestCase):
    def test_rigid_motion(self):
        r = one_element()
        for angle in (15, 75, 120):
            a = math.radians(angle)
            c, s = math.cos(a), math.sin(a)
            Q = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            motion = r.X @ Q.T + np.array([1., 2., -3.]) - r.X
            self.assertLess(r.strain(motion, finite=True)[0], 1e-10)
            self.assertAlmostEqual(r.strain(motion)[0], 100 * (1 - c))
            motion = r.X @ np.diag([1.019, .977, 1.]) @ Q.T - r.X
            self.assertAlmostEqual(r.strain(motion, finite=True)[0], 2.3)

    def test_invalid_element(self):
        for factor in (-1., 0., np.nan):
            with self.assertRaises(ValueError):
                R.principal_extensions(np.diag([factor, 1., 1.]))

    def test_tangent_constraint(self):
        K = np.array([[2., .1], [.1, 3.]])
        f = np.array([1., -2.])
        h = np.array([.3, .7])
        du, dk = R.constrained_step(lambda b: np.linalg.solve(K, b), h, f, .04)
        np.testing.assert_allclose(K @ du - f * dk, h, atol=1e-14)
        self.assertAlmostEqual(float(f @ du), .04)
        with self.assertRaises(RuntimeError):
            R.constrained_step(lambda b: -b, h, f, .04)

    def test_uniaxial_newton(self):
        r = one_element()
        # Constant first Piola traction P N on the oblique face. The three
        # midside nodes take equal shares of the resultant. Projected area 1/2.
        pattern = np.zeros(30)
        pattern[3 * np.array([5, 8, 9])] = 1 / 3
        with patch.object(R, "solver", dense_solver):
            for e in (.02, -.02):
                d = np.zeros((10, 3))
                d[:, 0] = r.X[:, 0] * e
                f = pattern * np.sign(e)
                expected = abs(.5 * r.mod[0] * (1 + e) * (e + .5 * e**2))
                u, load = r.large(f, target=float(f @ d.ravel()))
                np.testing.assert_allclose(u, d, atol=1e-11)
                self.assertAlmostEqual(load, expected, places=7)
                self.assertAlmostEqual(r.strain(u, finite=True)[0], 2.)
                np.testing.assert_allclose(r.large(expected * f), d, atol=2e-6)


if __name__ == "__main__":
    unittest.main()
