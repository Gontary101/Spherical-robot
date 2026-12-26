"""Connect the material on the drawing to the three structural solvers."""
from types import SimpleNamespace
import unittest

import numpy as np

import body as B
import calc_body as C
import calc_drop as D
import calc_landing as L
import calc_modules as loads


class Pan(unittest.TestCase):
    def test_certificates(self):
        drawing = B.SPEC["belly_pan"]
        self.assertIn("6061", drawing["material"])
        self.assertIn("T6 after forming", drawing["material"])
        self.assertIn("Form O", drawing["process"])
        self.assertIn("solution treat", drawing["process"])
        self.assertIn("age to T6", drawing["process"])
        self.assertIn("after ageing", drawing["finish"])
        self.assertEqual(B.BEND["pan"][:2], (1.5, 1.5))
        self.assertEqual(B.ZB[1] - B.ZB[0], B.TP)
        self.assertEqual(D.metal("pan"), D.metal("belly_pan"))
        self.assertEqual(D.metal("pan"), C.PAN_MATERIAL)
        self.assertEqual(C.SY[C.PAN_MATERIAL], 230)
        self.assertEqual(D.LIFE_AL[C.PAN_MATERIAL], (260, 90))
        self.assertIn("proof >=230 MPa", drawing["material"])
        self.assertIn("tensile >=260 MPa", drawing["material"])

    def test_no_upgrade_to_other_sheet_parts(self):
        for name, sy in (("belly_pan", 230), ("drawer_F", 193), ("drawer_R", 193),
                         ("mast_box", 193), ("plate_L", 430), ("plate_R", 430), ("deck", 430)):
            with self.subTest(name=name):
                self.assertEqual(C.SY[D.metal(name)], sy)
                self.assertEqual(loads.strong(SimpleNamespace(name=name, rho="al")), sy)

    def test_elastic_reciprocity_and_mass(self):
        # A floating frame has six rigid motions. Only balanced wrenches
        # are work-conjugate to the elastic relative displacements. Test
        # Maxwell-Betti on that subspace for each wheel contact condition.
        data = L.load()
        for state, (hits, *_) in L.STATES.items():
            f = L.Landing(data, state)
            M, R = f.M, f.R
            mass = (R[:, 0] @ M @ R[:, 0] + len(hits) * L.M_RIM) * 1000
            self.assertAlmostEqual(mass, 35.693006 + 4, places=4)
            P = np.eye(len(M)) - R @ np.linalg.solve(R.T @ M @ R, R.T @ M)
            S = np.linalg.cholesky(M).T
            Q = S @ P @ data["F"] @ P.T @ S.T
            scale = np.linalg.norm(Q)
            self.assertLess(np.linalg.norm(Q - Q.T), 1.e-7 * scale)
            modes = np.linalg.eigvalsh((Q + Q.T) * .5)
            self.assertGreater(modes.min(), -1.e-9 * scale)
            self.assertEqual(np.count_nonzero(modes > 1.e-9 * scale), len(Q) - 6)


if __name__ == "__main__":
    unittest.main()
