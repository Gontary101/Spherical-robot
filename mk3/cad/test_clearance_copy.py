"""The temporary tessellation copy keeps the drilled nut seats on both sides."""
import unittest

import body as B
from clearance_copy import for_mesh, volume
import tri


class ClearanceCopy(unittest.TestCase):
    def test_drilled_sectors(self):
        kit = B.Kit()
        B.frame(kit)
        parts = {p.name: p for p in kit.P}
        names = {"plate_rim_L4", "plate_rim_R4"}
        B.kernel.apply_joints(parts, [j for j in kit.J if names.intersection(j.members)])
        for name in sorted(names):
            p = parts[name]
            before = len(p.shape.Faces())
            v = volume(p.shape)
            q = for_mesh(p)
            self.assertEqual(len(p.shape.Faces()), before)
            self.assertGreater(len(q.Faces()), before)
            self.assertAlmostEqual(volume(q), v, delta=1.e-3)
            holes = lambda s: sum(len(f.innerWires()) for f in s.Faces())
            self.assertGreater(holes(p.shape), 0)
            self.assertEqual(holes(q), holes(p.shape))
            tri.tri(q, .05)
        other = parts["plate_rim_L3"]
        self.assertIs(for_mesh(other), other.shape)
