"""Known answers for the CAD to simulation comparison. No robot build needed."""
import contextlib
import copy
import io
from pathlib import Path
import sys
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

    def test_compiled_model(self):
        # Check the model passed to the integrator, including XML rounding and the
        # orientation of the principal axes. Use the stowed, unloaded configuration.
        sys.path.insert(0, str(Path(T.HERE).parent / "sim"))
        import model
        import mujoco

        table = T.table()
        m = mujoco.MjModel.from_xml_string(model.build_xml())
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        b = m.body("base").id
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, m.body_iquat[b])
        R = R.reshape(3, 3)
        inertia = R @ np.diag(m.body_inertia[b]) @ R.T
        # The XML uses four decimal places for kg, five for m and six for kg m².
        self.assertAlmostEqual(m.body_mass.sum(), sum(q["mass"] for q in table.values()), delta=5e-5 * (m.nbody - 1))
        np.testing.assert_allclose(m.body_ipos[b], table["base"]["com"], rtol=0, atol=5.1e-6)
        np.testing.assert_allclose(inertia, table["base"]["I"], rtol=0, atol=5.1e-7)
        self.assertGreaterEqual(1000 * (d.xpos[b, 2] - d.subtree_com[b, 2]), T.S.COM_BELOW_MIN)

    def test_invalid_inputs(self):
        for I in ([1, 1, 3], [0, 1, 1], [1, np.nan, 1], [[1, 0, 0], [.04, 1, 0], [0, 0, 1]]):
            with self.assertRaises(ValueError):
                T.inertia_matrix(I)
        self.cad["wheelR"]["mass"] = np.nan
        with self.assertRaises(ValueError):
            self.compare()


if __name__ == "__main__":
    unittest.main()
