"""Known answers for the seat, its transfer to the stator and the freeze interface."""
import math
import unittest

import numpy as np

import belt_support as S
import body as B
import calc_belt as CB
import freeze
import iface as I
import service


class Belt(unittest.TestCase):
    def setUp(self):
        self.c = np.array([244., -1., 40.])
        self.r = np.array([[230.93, -65., -57.58], [226.99, -80., 60.82], [203.52, -80., 117.5]])-self.c
        self.axes = np.tile([0., 1., 0.], (3, 1))

    def test_exact_recovery_without_support(self):
        k, X = np.diag([.4, 1., .4]), S.points(self.r)
        A = sum(m.T@k@m for m in X)+np.diag([0.]*3 + [1.e-3]*3)
        f, t, w, _ = S.rigid('F', self.c, self.r, self.axes, 90000., 0.)
        np.testing.assert_allclose(f, k@X@np.linalg.solve(A, np.eye(6)[:, :3]), atol=1e-10)
        self.assertEqual(np.count_nonzero(t), 0)
        self.assertEqual(np.count_nonzero(w), 0)

    def test_equilibrium_and_half_turn(self):
        k = 90000.
        turn = np.diag([-1., -1., 1.])
        f, t, w, _ = S.rigid('F', self.c, self.r, self.axes, k, 12./2.3)
        p, _, a = S.seat('F')
        result = np.einsum('eji,ejk->ik', S.points(p-self.c), t)*a
        np.testing.assert_allclose(w, result, atol=1e-10)
        result += np.einsum('eji,ejk->ik', S.points(self.r), f)
        # Match the tiny rotational spring in the screw table.
        np.testing.assert_allclose(result[:3], np.eye(3), atol=1e-11)
        np.testing.assert_allclose(result[3:], 0., atol=.001)
        other = S.rigid('R', self.c@turn, self.r@turn, self.axes@turn, k, 12./2.3)
        np.testing.assert_allclose(other[0], turn@f@turn, atol=1e-10)
        np.testing.assert_allclose(other[1], turn@t@turn, atol=1e-10)

    def test_integration_refinement(self):
        base = S.rigid('F', self.c, self.r, self.axes, 90000., 12./2.3, 64)
        fine = S.rigid('F', self.c, self.r, self.axes, 90000., 12./2.3, 256)
        for i in [0, 2]:
            self.assertLess(np.linalg.norm(base[i]-fine[i])/np.linalg.norm(fine[i]), .001)

    def test_motor_load_adds_even_when_opposed(self):
        a = np.arange(10)*np.pi/5.
        p = np.column_stack((53*np.cos(a), np.zeros_like(a), 53*np.sin(a)))
        axes = np.tile([0., 1., 0.], (10, 1))
        can = np.tile([100., 100.], (10, 1))
        arm = S.carrier(np.zeros(3), p, axes, can, np.full((10, 3), .6))
        w = np.zeros((6, 1))
        w[0] = 100.
        self.assertAlmostEqual(S.combined(arm, np.zeros(3), w), .7)
        self.assertAlmostEqual(S.combined(arm, np.zeros(3), -w), .7)
        self.assertGreater(S.combined(arm, [0., 90., 0.], w), .7)

    def test_seat_and_adhesive_geometry(self):
        a = math.radians(I.BELT_HALF)
        for side in (-1, 1):
            seat = I.belt_sector(side, True)
            rim = I.belt_sector(side, False)
            self.assertAlmostEqual(seat.Volume(), a*(62.3**2-60**2)*12.9)
            self.assertAlmostEqual(rim.distance(seat), 0.)
            self.assertAlmostEqual(sum(s.Volume() for s in rim.intersect(seat).Solids()), 0.)
        self.assertAlmostEqual(sum(x.Volume() for x in B.camera_beds()), 4*22*43*.25)
        p, _, area = S.seat('F')
        self.assertLess(len(p)*area, 2*a*60*12.9)
        self.assertTrue(np.all((p[:, 1] > 18.5)&(p[:, 1] < 31.4)))

    def test_missing_bond_is_a_failure(self):
        with self.assertRaises(ValueError):
            S.extras({}, 'F')
        with self.assertRaises(ValueError):
            CB.tributary(np.array([True]), np.array([0.]), np.array([0.]), [0., 0.], [1., 1.])

    def test_freeze_and_replacement(self):
        entry = next(s for s in freeze.STEPS if s[0] == 'calc belt')
        self.assertEqual(entry[1], ['calc_belt.py', '--case', 'all'])
        self.assertEqual(entry[2], ('build', 'landing in time'))
        jobs = [k for k, v in service.JOBS.items() if any(s[0] == 'belt panel' for s in v)]
        self.assertGreaterEqual(len(jobs), 4)
        for k in jobs:
            self.assertIn('fixed stator', service.NOTES[k])
            self.assertIn('BELT.md', service.NOTES[k])


if __name__ == '__main__':
    unittest.main()
