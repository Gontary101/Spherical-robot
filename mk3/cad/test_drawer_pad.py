"""Cross-section of the pads during straight drawer extraction, in millimetres."""
import unittest

import body as B
from base import box


class DrawerPad(unittest.TestCase):
    def test_insert_wall_and_running_clearance(self):
        face = B.drawer_face()
        self.assertTrue(face.isValid())
        self.assertEqual(len(face.Solids()), 1)
        # Intersect the actual B-rep locally. A global bound would include
        # the outer lip, which stays outside the flange as the drawer moves.
        across = B.YP - B.H_BACKING
        for sign, part in ((1, face), (-1, B.c2(face))):
            for y, top in B.FACE_SCREWS:
                if y > 0:
                    continue
                z = B.DZ[1] - 2*B.TS - 5 if top > 0 else B.DZ[0] + B.TS + 5
                cut = box(B.X_FL - 3, B.X_FL + 3, -70., -1., z - 1, z + 1)
                section = part.intersect(cut if sign == 1 else B.c2(cut))
                self.assertEqual(len(section.Solids()), 1)
                bb = section.BoundingBox()
                edge = -bb.ymin if sign == 1 else bb.ymax
                self.assertGreaterEqual(across - edge, 1.2 - 1.e-6)
                self.assertGreaterEqual(edge + y - 2., 3.5 - 1.e-6)
        self.assertGreaterEqual(across - B.DY, .7 - 1.e-6)


if __name__ == "__main__":
    unittest.main()
