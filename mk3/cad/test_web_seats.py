"""Only a connected, non-intersecting carrier can travel with a rim segment."""
import contextlib
import io
from types import SimpleNamespace
import unittest

import cadquery as cq
import calc_ring as R


def box(x, y, z, w=60., h=1., t=1.):
    return cq.Solid.makeBox(w, h, t, cq.Vector(x, y, z))


class Seats(unittest.TestCase):
    def setUp(self):
        shapes = {"plate_rim_L0": box(0, 0, 0), "flex_guide_L": box(0, 0, 1),
                  "flex_guide_cap_L": box(0, 0, 2), "plate_rim_R4": box(0, 5, 0),
                  "flex_guide_R": box(0, 5, 1, 60., .65),
                  "flex_guide_cap_R": box(0, 5, 2), "flex_saddle_R": box(0, 5.65, 1, 60., .35),
                  "flex_guide_probe": box(0, 9, 0), "plate_rim_R3": box(0, 8, 1)}
        self.P = {n: SimpleNamespace(shape=s, body="base") for n, s in shapes.items()}
        self.links = [(a, b, "bond") for a, b in (
            ("flex_guide_cap_L", "flex_guide_L"), ("flex_guide_L", "plate_rim_L0"),
            ("flex_guide_cap_R", "flex_guide_R"), ("flex_guide_R", "plate_rim_R4"),
            ("flex_saddle_R", "plate_rim_R4"), ("flex_saddle_R", "flex_guide_R"))]

    def measured(self):
        with contextlib.redirect_stdout(io.StringIO()):
            return R.on_web(self.P, self.links)

    def test_seats_not_prefix(self):
        self.assertEqual(self.measured(), dict(flex_guide_L="plate_rim_L0",
            flex_guide_cap_L="plate_rim_L0", flex_guide_R="plate_rim_R4",
            flex_guide_cap_R="plate_rim_R4", flex_saddle_R="plate_rim_R4"))

    def test_missing_link(self):
        self.links.pop(0)
        with self.assertRaisesRegex(ValueError, "assembly link missing"):
            self.measured()

    def test_gap_interference_and_short_land(self):
        for z, w in ((2.01, 60.), (1.99, 60.), (2., 22.)):
            self.P["flex_guide_cap_L"].shape = box(0, 0, z, w)
            with self.subTest(z=z, w=w), self.assertRaises(ValueError):
                self.measured()

    def test_point_contact(self):
        with self.assertRaises(ValueError):
            R._bond(box(0, 0, 0), box(60, 1, 1))

    def test_adjoining_segment(self):
        self.P["plate_rim_R3"].shape = box(0, 6.99, 1)
        with self.assertRaisesRegex(ValueError, "less than 1 mm"):
            self.measured()


if __name__ == "__main__":
    unittest.main()
