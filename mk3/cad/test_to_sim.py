"""Known answers for the CAD to simulation comparison. No robot build needed."""
import contextlib
import copy
import io
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import to_sim as T


class MassComparison(unittest.TestCase):
    def setUp(self):
        self.sim = T.table()
        self.sim["base"]["I"] = [1., 1., 1.]
        self.cad = copy.deepcopy(self.sim)
        self.origins = dict.fromkeys(self.sim, np.zeros(3))

    def compare(self):
        with contextlib.redirect_stdout(io.StringIO()):
            return T.compare(self.cad, self.sim, self.origins)

    def test_equal_diagonals_do_not_bound_oblique_axes(self):
        self.cad["base"]["I"] = [[1, .04, 0], [.04, 1, 0], [0, 0, 1]]
        self.assertEqual(self.compare(), ["body inertia about worst axis, kg m2"])

    def test_rotated_anisotropic_reference(self):
        Q = Rotation.from_rotvec([.2, -.8, .7]).as_matrix()
        sim = Q @ np.diag([2., 3., 4.]) @ Q.T
        cad = Q @ np.diag([2., 2.85, 4.08]) @ Q.T
        axis, error = T.worst_axis(cad, sim)
        self.assertAlmostEqual(error, .05)
        self.assertAlmostEqual(abs(axis @ Q[:, 1]), 1.)

    def test_inclusive_limit(self):
        self.cad["base"]["I"] = [1.03, .97, 1]
        self.assertEqual(self.compare(), [])
        self.cad["base"]["I"][0] += 1e-8
        self.assertTrue(self.compare())

    def test_invalid_inputs(self):
        for I in ([1, 1, 3], [0, 1, 1], [1, np.nan, 1], [[1, 0, 0], [.04, 1, 0], [0, 0, 1]]):
            with self.assertRaises(ValueError):
                T.inertia_matrix(I)
        self.cad["wheelR"]["mass"] = np.nan
        with self.assertRaises(ValueError):
            self.compare()


if __name__ == "__main__":
    unittest.main()
