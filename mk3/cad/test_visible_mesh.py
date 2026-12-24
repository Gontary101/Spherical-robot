"""Surface topology on the thin light harness and C1 rear rim, in both hands."""
from types import SimpleNamespace
import unittest

import body
from clearance_copy import volume
import light_flex as flex
import mesh


class Exterior(unittest.TestCase):
    def check_part(self, name, solid, render):
        part = SimpleNamespace(shape=solid, kind="made", render=render, name=name)
        v = volume(solid)
        self.assertAlmostEqual(volume(mesh.outside(part)), v, delta=1e-3)
        m = mesh.part_mesh(part)
        self.assertTrue(m.is_watertight and m.is_volume, name)
        self.assertEqual(m.body_count, 1, name)
        self.assertAlmostEqual(1e9 * m.volume, v, delta=.01 * v, msg=name)
        self.assertAlmostEqual(volume(solid), v, delta=1e-8)

    def test_right_saddle_has_no_interior_faces(self):
        q, _ = flex.local("R")
        self.check_part("flex_saddle_R", flex.place("R", q["flex_saddle"]), "rubber")

    def test_led_laminate(self):
        for side in ("L", "R"):
            q, _ = flex.local(side)
            for name in ("flex_guide_cap", "flex_guide", "led_lead"):
                self.check_part(name+"_"+side, flex.place(side, q[name]), flex.BUILD[name][-1])

    def test_rim(self):
        q = list(body.rims())[4]
        self.check_part("plate_rim_L4", q, "nylon")
        self.check_part("plate_rim_R4", body.c2(q), "nylon")


if __name__ == "__main__":
    unittest.main()
