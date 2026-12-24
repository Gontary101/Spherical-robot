"""Small known-answer checks for the two optional clearance probes."""
import io
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import probe_interfaces as D
import probe_skate as S


class Diagnostics(unittest.TestCase):
    def test_support(self):
        new = S.relieved()
        self.assertTrue(new.isValid())
        self.assertEqual(len(new.Solids()), 1)
        self.assertAlmostEqual(new.BoundingBox().ymax, 54., places=4)
        self.assertAlmostEqual(new.BoundingBox().zmax, 40., places=4)
        self.assertAlmostEqual(new.BoundingBox().ymin, 33., places=4)

    def test_relief_removes_only_polyurethane(self):
        new = S.A.outer_tread()
        core, stock, _, _ = S.A.skate_parts()
        self.assertAlmostEqual(new.Volume(), 46039.76, places=2)
        self.assertLess(new.cut(stock).Volume(), 1.e-5)
        self.assertLess(new.intersect(core).Volume(), 1.e-5)
        self.assertAlmostEqual(.057 * new.Volume() / stock.Volume(), .04799, places=5)

    def test_true_angle(self):
        with redirect_stdout(io.StringIO()):
            angle = D.static()
        # The lower cut stays at z=-181 when the blank radius changes.
        self.assertAlmostEqual(244.5 * np.sin(np.radians(angle)), -181., places=7)
        with patch.object(D.B, "R_PLATE", 246.), redirect_stdout(io.StringIO()):
            self.assertAlmostEqual(D.static(), -47.37251967, places=5)
        self.assertLess(angle, -46.5)
        self.assertGreater(angle, -48.)

    def test_clamping(self):
        radii = [257., 268., 284.]
        st = [(r-2, r+2, np.radians(t), .05) for t in (-40., -24.) for r in radii]
        pl = SimpleNamespace(st=st, rr=np.tile(radii, 2))
        r = dict(metal=np.repeat([1., 3.], 3), bend=np.repeat([2., 4.], 3))
        with redirect_stdout(io.StringIO()) as out:
            plate, wire = D.displacements(pl, r, -48., np.array(radii))
        self.assertIn("beyond", out.getvalue())
        np.testing.assert_allclose(plate, 1.)
        np.testing.assert_allclose(wire, 2.)
        plate, wire = D.displacements(pl, r, -32., np.array(radii))
        np.testing.assert_allclose(plate, 2.)
        np.testing.assert_allclose(wire, 3.)

    def test_named_pair_and_raw_distance(self):
        with redirect_stdout(io.StringIO()) as out:
            D.nearest("wire", np.array([[4., 7.]]), np.array([[4., 9.], [6., 9.]]),
                      np.array([[4., 7.3], [6., 7.]]), ["stop_strip", "metal"])
        self.assertIn("raw 0.30000", out.getvalue())
        self.assertIn("corrected 0.00000", out.getvalue())
        self.assertIn("source stop_strip", out.getvalue())

    def test_direct_plate_displacement(self):
        pl = SimpleNamespace(edge_nodes=(np.array([[246.,65.,0.]]), np.array([[[1.],[-2.],[0.]]])))
        with patch.object(D, "samples", return_value=np.array([[247.,63.]])), redirect_stdout(io.StringIO()) as out:
            D.plate_nodes(pl, dict(q=np.ones(1)))
        self.assertIn("(0.0, 0.0", out.getvalue())


if __name__ == "__main__":
    unittest.main()
