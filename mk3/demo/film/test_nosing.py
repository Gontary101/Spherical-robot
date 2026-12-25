"""Wheel support regressions on measured meshes. Run with Blender Python."""

import importlib.util
import unittest

import numpy as np

if importlib.util.find_spec("bpy"):
    import verify


@unittest.skipUnless(importlib.util.find_spec("bpy"), "Blender Python required")
class StairNosing(unittest.TestCase):
    def setUp(self):
        # The lowest vertices see 20 mm of air. Only the raised tread is
        # on the landing. The two wheels supply independent witnesses.
        self.tri = np.array([(0, 1, 2), (0, 2, 3)], dtype=np.int32)
        self.v = np.array([[-.1, -.2, 0.02], [-.1, .2, 0.02],
                           [.1, .2, .09005], [.1, -.2, .09005]])
        self.env = [self.step(0., -.2, 0.), self.step(.09, 0., .2)]

    def step(self, z, left=0., right=.2, slope=0., kind="world"):
        v = np.array([[left, -.5, z], [right, -.5, z],
                      [right, .5, z], [left, .5, z]])
        v[:, 2] += slope * (v[:, 0] - .1)
        return verify.Mesh("step", "world", v, self.tri, kind)

    def tyre(self, dx=0., lift=0., group="wheelL", kind="tread"):
        return verify.Mesh("tyre", group, self.v + [dx, 0., lift], self.tri, kind)

    def supports(self, *tyres):
        return verify.wheel_support(tyres, self.env, lambda x, y: .09 if x >= 0 else 0.)

    def test_independent_lift(self):
        right = self.tyre(group="wheelR")
        both = self.supports(self.tyre(), right)
        self.assertEqual(set(both), {"wheelL", "wheelR"})
        for value in both.values():
            self.assertAlmostEqual(value["gap"], 0.00005, places=7)
            self.assertAlmostEqual(value["normal"][2], 1.)
        self.assertEqual(set(self.supports(self.tyre(lift=.02), right)), {"wheelR"})
        self.assertEqual(self.supports(self.tyre(lift=.02)), {})

    def test_measurement_limit(self):
        for gap, supported in ((.00799, True), (.00801, False), (-.0001, False)):
            self.assertEqual(bool(self.supports(self.tyre(lift=gap - .00005))), supported)

    def test_riser_and_occlusion(self):
        self.env = [self.step(.09, slope=3.)]
        self.assertFalse(self.supports(self.tyre()))
        self.env = [self.step(.09), self.step(.091, kind="clutter")]
        self.assertFalse(self.supports(self.tyre()))

    def test_disallowed_contacts(self):
        self.assertFalse(self.supports(self.tyre(group="base")))
        self.assertFalse(self.supports(self.tyre(kind="robot")))
        self.assertFalse(self.supports(self.tyre(dx=.5)))


if __name__ == "__main__":
    unittest.main()
