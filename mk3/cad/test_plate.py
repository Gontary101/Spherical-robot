"""Known-answer checks of the plate load transfer and the tetrahedral mesh. No physical tests."""
import json
from pathlib import Path
import tempfile
import unittest

import gmsh
import numpy as np

import calc_plate as P


class BearingTest(unittest.TestCase):
    def setUp(self):
        self.table = json.loads(Path(P.__file__).with_name("tilt.json").read_text())

    def test_complete_table(self):
        self.assertEqual(P.bearing_errors(self.table), [])

    def test_missing_and_old_cases(self):
        del self.table["LC8"]
        self.table["LC7"][1] = 80.
        self.assertEqual(P.bearing_errors(self.table), ["LC7", "LC8"])

    def test_nonfinite_or_inconsistent(self):
        self.table["slab A"][5] = float("nan")
        self.table["slab B"][2] -= 50.
        self.table["slab C"][3] *= -1.
        self.assertEqual(P.bearing_errors(self.table), ["slab A", "slab B", "slab C"])


class RingTest(unittest.TestCase):
    def setUp(self):
        # Uneven sampling, deliberately no diametrically opposed pairs.
        a = np.array([0., .05, .2, .4, 1.8, 2.45, 3.8, 4.1, 5.2])
        self.r = 50 * np.stack((np.cos(a), np.zeros_like(a), np.sin(a)), axis=1)
        self.fit, self.loads = P.ring_modes(self.r)

    def test_six_unit_loads(self):
        w = [P.on_ring(f, self.r + P.C0) for f in self.loads]
        np.testing.assert_allclose(w, np.eye(6), atol=2e-12)

    def test_virtual_work(self):
        wrench = np.array([300., -90., 42., 67., 98., -59.])
        load = np.einsum("i,ijk->jk", wrench, self.loads)
        disp = np.random.default_rng(42).normal(size=self.r.shape)
        shift = self.fit @ disp.ravel()
        work = wrench[:3] @ shift[:3] + 1000 * (wrench[3:] @ shift[3:])
        self.assertAlmostEqual(work, np.sum(load * disp), places=9)

    def test_rigid_motion(self):
        x = np.array([2., .4, 1., .012, -.003, .005])
        disp = x[:3] + np.cross(x[3:], self.r)
        np.testing.assert_allclose(self.fit @ disp.ravel(), x, atol=1e-12)

    def test_collinear_is_not_a_ring(self):
        with self.assertRaises(ValueError):
            P.ring_modes(np.array([[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]]))


class MeshTest(unittest.TestCase):
    def test_box_volume_and_ccx_order(self):
        plate = P.Plate.__new__(P.Plate)
        with tempfile.TemporaryDirectory() as tmp:
            ids, T = plate.mesh(P.box(0, 10, 0, 6, 0, 4), 2., tmp)
        self.assertFalse(gmsh.isInitialized())
        X = plate.P[np.searchsorted(ids, T)]
        corners = X[:, :4]
        det = np.linalg.det(corners[:, 1:] - corners[:, :1])
        self.assertTrue((det > 0).all())
        self.assertAlmostEqual(det.sum() / 6, 240.)
        for k, (a, b) in enumerate(((0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)), 4):
            np.testing.assert_allclose(X[:, k], .5 * (X[:, a] + X[:, b]), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
