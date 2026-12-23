"""Known answers for the simulated arch/plate joint. No physical tests."""
import importlib.util
import unittest

import numpy as np
import scipy.sparse as sp

import probe_arch as P


def pair():
    """Two quadratic tets meeting on an xz triangle of area 1 mm²."""
    X = [[0., -65., 0.], [2., -65., 0.], [0., -65., 1.], [0., -66., 0.], [0., -64., 0.]]
    mid = {}
    T = []
    for vertices in ((0, 1, 2, 3), (0, 2, 1, 4)):
        row = list(vertices)
        for i, j in ((0, 1), (1, 2), (2, 0), (0, 3), (2, 3), (1, 3)):
            a, b = sorted((vertices[i], vertices[j]))
            if (a, b) not in mid:
                mid[a, b] = len(X)
                X.append(np.mean((X[a], X[b]), axis=0))
            row.append(mid[a, b])
        T.append(row)
    return np.array(X), {"plate_R": np.array(T)}


class TestArch(unittest.TestCase):
    def setUp(self):
        X, el = pair()
        self.j = P.Bond(1200., 500.)
        self.X = self.j.split(X, el)
        self.assertEqual(len(np.intersect1d(*el["plate_R"])), 0)
        np.testing.assert_allclose(self.j.area, [1.])
        U = self.j.stiffness(np.arange(self.X.size))
        self.K = U + U.T - sp.diags(U.diagonal())

    def test_constant_jump(self):
        j = self.j
        u = np.zeros_like(self.X)
        u[j.left] = [.003, .005, -.004]
        F = (self.K @ u.ravel()).reshape(u.shape)
        np.testing.assert_allclose(F[j.left].sum(0), [1.5, 6., -2.])
        np.testing.assert_allclose(F.sum(0), 0., atol=1e-12)
        np.testing.assert_allclose(np.cross(self.X, F).sum(0), 0., atol=1e-12)
        np.testing.assert_allclose(j.bounds(u), [[6., 0., 2.5]]*2)
        np.testing.assert_allclose(j.bounds(-u), [[0., 6., 2.5]]*2)

    def test_quadratic_work(self):
        # x=2*b where b is barycentric. Mean of b^4 on a triangle is 1/15.
        u = np.zeros_like(self.X)
        u[self.j.left, 1] = self.X[self.j.left, 0]**2
        self.assertAlmostEqual(u.ravel() @ self.K @ u.ravel(), 1200.*16/15)
        u[:, :] = [1., 2., 3.] + np.cross([.5, .2, -.1], self.X)
        np.testing.assert_allclose(self.K @ u.ravel(), 0., atol=1e-11)

    def test_bound_covers_interior_peak(self):
        u = np.zeros_like(self.X)
        # Exact maximum at x=.6, between nodes.
        u[self.j.left, 1] = (1 - (self.X[self.j.left, 0] - .6)**2)/1200.
        low, high = self.j.bounds(u)
        self.assertLess(low[0], 1.)
        self.assertGreaterEqual(high[0], 1.)

    def test_free_dofs(self):
        free = np.arange(self.X.size)[::-2]
        new = np.full(self.X.size, -1)
        new[free] = np.arange(len(free))
        K = self.j.stiffness(new)
        np.testing.assert_allclose(K.toarray(), np.triu(self.K[free][:, free].toarray()))

    @unittest.skipUnless(importlib.util.find_spec("pypardiso"), "optional frame solver")
    def test_rigid_jump_solution(self):
        # Clamp the entire plate tetrahedron. A constant traction on the
        # other side produces a uniform jump and no strain in either metal.
        fr = P.D.Frame.__new__(P.D.Frame)
        X, fr.el = pair()
        j = fr.interface = P.Bond(1200., 500.)
        fr.X = j.split(X, fr.el)
        arch = fr.el["plate_R"][0]
        fr.free = np.sort((arch[:, None]*3 + np.arange(3)).ravel())
        fr.R = []
        for axis in np.eye(3):
            q = np.zeros_like(fr.X)
            q[j.right[j.faces[0, 3:]]] = axis/3
            fr.R.append(q)
        fr.U = fr.solved()
        for k, axis in enumerate(np.eye(3)):
            np.testing.assert_allclose(fr.U[arch, :, k], np.broadcast_to(axis/j.k, (10, 3)), atol=1e-10)
        np.testing.assert_allclose(fr.stress(fr.el["plate_R"], np.eye(3)), 0., atol=1e-8)

    def test_fails_closed(self):
        X, el = pair()
        X[0, 1] -= .1
        with self.assertRaises(ValueError):
            self.j.split(X, el)
        for value in (0., -1., np.nan, np.inf):
            with self.assertRaises(ValueError):
                P.Bond(value, 1.)


if __name__ == "__main__":
    unittest.main()
