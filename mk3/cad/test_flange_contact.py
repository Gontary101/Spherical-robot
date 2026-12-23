import itertools
import unittest
import numpy as np
from flange_contact import solve, verify, Mixed


class Contact(unittest.TestCase):
    def test_one_way_inconsistency(self):
        # G=1.5 includes clamped S=0.5. Loose ring can move 2 mm/N.
        # The flange closes after 0.2 mm. Old wheel load is 2 N.
        c = Mixed(np.array([[1.5]]), np.array([[0.5]]), np.array([[2.0, -1.0], [-1.0, 2.0]]), np.array([0.2]))
        N = c.contact(np.array([-3.0]), np.array([True]))
        np.testing.assert_allclose(N, 1.16)
        np.testing.assert_allclose(c.last.force, [1.16, 0.48])
        self.assertAlmostEqual(c.replay(np.array([2.0]))["open_loaded_mm"], 2.1)
        self.assertAlmostEqual(c.replay(N)["open_loaded_mm"], 0.0)

    def test_open_flange(self):
        c = Mixed(np.eye(1), np.eye(1), np.array([[2.0, -0.3], [-0.3, 1.0]]), np.array([0.4]))
        c.contact(np.array([-2.0]), np.array([True]))
        np.testing.assert_allclose(c.last.force, [1.0, 0.0])

    def test_disabled_radial_meet(self):
        c = Mixed(np.eye(1), np.eye(1), np.array([[2.0, -0.3], [-0.3, 1.0]]), np.array([0.0]))
        c.contact(np.array([-2.0]), np.array([False]))
        np.testing.assert_allclose(c.last.force, 0.0)

    def test_random_spd_against_exhaustive_active_sets(self):
        rng = np.random.default_rng(42)
        for _ in range(80):
            H = rng.standard_normal((6, 6))
            M = H.T @ H + np.diag(np.full(6, 0.5))
            b = rng.normal(size=6)
            eligible = rng.random(6) > 0.2
            s = solve(M, b, eligible)
            for mask in itertools.product((False, True), repeat=6):
                a = np.array(mask)
                if (a & ~eligible).any():
                    continue
                z = np.zeros(6)
                z[a] = np.linalg.solve(M[np.ix_(a, a)], -b[a])
                if z.min() >= -1.0e-8 and np.all((b + M @ z)[eligible] >= -1.0e-8):
                    np.testing.assert_allclose(z, s.force, atol=1.0e-8)
                    break
            else:
                self.fail("no exhaustive solution")

    def test_bad_solution(self):
        with self.assertRaises(RuntimeError):
            verify(np.eye(1), np.array([-2.0]), np.array([True]), np.array([1.0]))
        with self.assertRaises(ValueError):
            solve(np.eye(1), np.array([np.nan]), np.array([True]))

    def test_bend_includes_both_reactions(self):
        W = np.array([[2.0, -1.0], [-1.0, 2.0]])
        c = Mixed(np.array([[1.5]]), np.array([[0.5]]), W, np.array([0.2]))
        with self.assertRaises(ValueError):
            c.bend(np.array([1.0]))
        n = c.contact(np.array([-3.0]), np.array([True]))
        np.testing.assert_allclose(c.bend(n), [1.84])
        with self.assertRaises(ValueError):
            c.bend(np.array([2.0]))
        c.contact(np.array([1.0]), np.array([True]))
        np.testing.assert_allclose(c.bend(np.zeros(1)), [0.0])
        np.testing.assert_allclose(W, [[2.0, -1.0], [-1.0, 2.0]])

    def test_invalid_problem(self):
        for value in (np.nan, 0.0, -1.0):
            with self.assertRaises(ValueError):
                solve(np.eye(1), [0.0], [True], tol=value)
        with self.assertRaises(ValueError):
            solve(np.eye(1), 1.0, [True])
