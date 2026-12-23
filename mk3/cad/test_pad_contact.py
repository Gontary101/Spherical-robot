"""Analytical checks of the common pressure footprint. No hardware tests."""
import unittest

import numpy as np

from pad_contact import footprint, surface


def pair(left, right):
    xyz, faces = [], []
    for y, side in ((60., left), (59.9, right)):
        part = []
        for p in np.asarray(side, dtype=float):
            part.append(np.arange(6) + len(xyz))
            xyz.extend((x, y, z) for x, z in np.vstack((p, (p + np.roll(p, -1, axis=0)) / 2)))
        faces.append(np.array(part))
    return np.array(xyz), *faces


class Contact(unittest.TestCase):
    def test_quadratic_work_nonmatching(self):
        # The overlap is [0,2] x [0,1]. Opposite diagonals, opposite overhangs.
        X, a, b = pair([[[-1, 0], [2, 0], [2, 1]], [[-1, 0], [2, 1], [-1, 1]]],
                       [[[0, 0], [3, 0], [0, 1]], [[0, 1], [3, 0], [3, 1]]])
        loads, area, c = footprint(X, a, b, (1.7, 0.1))
        self.assertAlmostEqual(area, 2.)
        np.testing.assert_allclose(c, [1., .5])
        for i, g in loads:
            x, _, z = X[i].T
            np.testing.assert_allclose(g @ np.array([x*0+1, x, z, x*x, x*z, z*z]).T,
                                       [1, 1, .5, 4/3, .5, 1/3], atol=1e-13)
        self.assertTrue(any(g.min() < 0 for i, g in loads))

    def test_disk(self):
        side = [[[-20, -20], [20, -20], [0, 20]]]
        X, a, b = pair(side, side)
        _, area, c = footprint(X, a, b, (1., -.5))
        self.assertAlmostEqual(area, 64 * 25 * np.sin(np.pi / 64))
        np.testing.assert_allclose(c, [1, -.5])

    def test_empty(self):
        X, a, b = pair([[[0, 0], [1, 0], [0, 1]]], [[[0, 0], [-1, 0], [0, -1]]])
        with self.assertRaisesRegex(ValueError, "no common material"):
            footprint(X, a, b, (0., 0.))

    def test_faces(self):
        p = np.array([[0, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 0]], dtype=float)
        mid = [(p[i] + p[j])/2 for i, j in ((0,1), (1,2), (0,2), (0,3), (2,3), (1,3))]
        f = surface(np.vstack((p, mid)), np.arange(10)[None], 0.)
        np.testing.assert_array_equal(f, [[0, 2, 3, 6, 8, 7]])


if __name__ == "__main__":
    unittest.main()
