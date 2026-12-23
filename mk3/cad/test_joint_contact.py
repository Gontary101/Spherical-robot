"""Exact solutions of reduced bearing and patch systems. No hardware tests."""
import unittest

import numpy as np

from joint_contact import Joint


class JointTest(unittest.TestCase):
    def test_isotropic_shrinkage(self):
        for size in (0., .3, 5.):
            u = np.array([.6, -.8])
            # c=4/8, radial plus angular dead band=.1+2*.1
            q = Joint(np.eye(2)).solve(-size*u, [0, 0], 2., 8., .1, .1)
            np.testing.assert_allclose(q.force, u*max(size-.3, 0)/1.5, atol=1e-8)

    def test_exactly_zero_moment(self):
        q = Joint(np.eye(2)).solve([-.9, 0], [1, 0], 2., 8., .1, .05)
        np.testing.assert_array_equal(q.force, [1, 0])

    def test_open_and_closed(self):
        H = np.array([[2., 0, .5], [0, 1, 0], [.5, 0, 1]])
        for force, gap in ((3., 0.), (0., .3)):
            x = np.array([1., -2., force])
            b = -H @ x + [-.5, 1., gap]
            ans = Joint(H).solve(b, [0, 0], 2., 8., 0., 0.)
            np.testing.assert_allclose(np.r_[ans.force, ans.compression], x, atol=1e-7)

    def test_rotation(self):
        h = np.array([[2., .1, .3], [.1, 1., -.2], [.3, -.2, 1.]])
        b = np.array([.05, -.13, -.09])
        centre = np.array([-1., 2.])
        Q = np.array([[.6, .8, 0.], [-.8, .6, 0.], [0., 0., 1.]])
        a = Joint(h).solve(b, centre, 35., 1e7, .003, .058)
        c = Joint(Q @ h @ Q.T).solve(Q @ b, Q[:2,:2] @ centre, 35., 1e7, .003, .058)
        np.testing.assert_allclose(Q[:2,:2] @ a.force, c.force, atol=1e-7)
        np.testing.assert_allclose(a.compression, c.compression, atol=1e-7)

    def test_reject_bad_model(self):
        with self.assertRaises(ValueError):
            Joint([[1, 2], [1, 1]])
        with self.assertRaises(np.linalg.LinAlgError):
            Joint([[1, 2], [2, 1]])
        with self.assertRaises(ValueError):
            Joint(np.eye(2)).solve([0, 0], [0, 0], 2., 8., 0., -.1)


if __name__ == "__main__":
    unittest.main()
