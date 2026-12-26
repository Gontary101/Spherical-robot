"""Section, fillets and tooling for the full-floating output shaft."""
import math
import unittest

import body as B
import calc_wheel as C
import checks
import wheel as W


class TestShaft(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.shaft = W.shaft()

    def test_blended_through_bore(self):
        s = self.shaft
        self.assertTrue(s.isValid())
        self.assertEqual(len(s.Solids()), 1)
        self.assertFalse(checks.mesher.slivers(s))
        fillets = [f for f in s.Faces() if f.geomType() == 'TORUS']
        self.assertEqual(len(fillets), 2)
        for f, r in zip(sorted(fillets, key=lambda x: x.Center().y),
                        (W.R_INPUT, W.R_OUTPUT)):
            # An intact quarter-torus projects to its radius in y.
            self.assertAlmostEqual(f.BoundingBox().ylen, r, places=5)
            self.assertAlmostEqual(f.Area(), 2 * math.pi * r *
                                   ((W.SH_D / 2 + r) * math.pi / 2 - r), places=4)
        bore = W.cyl(W.SH_BORE / 2 - .01, (0, W.Y_OUT - 1, 0), (0, W.Y_STAR + 10, 0))
        self.assertLess(s.intersect(bore).Volume(), 1.e-6)
        probe = W.cyl(W.SH_BORE / 2 + .01, (0, W.Y_OUT - 1, 0), (0, W.Y_STAR + 10, 0))
        height = W.Y_STAR + W.T_AL - .5 - W.Y_OUT
        expected = math.pi * .01 * (W.SH_BORE + .01) * height
        self.assertAlmostEqual(s.intersect(probe).Volume(), expected, places=5)

    def test_head_travel(self):
        # Shaft only, before holes. All nine SHCS heads travel through a
        # kidney slot, along the shank and right down to the output flange.
        self.assertEqual(len(W.RS04_OUT), 9)
        for d in W.RS04_OUT:
            with self.subTest(angle=d):
                r = B.kernel.SHCS[5][0] / 2
                head = W.cyl(r + .2, W.P3(18., d, W.Y_OUT + W.SH_FL + 1.e-4),
                             W.P3(18., d, W.Y_STAR + 10.))
                self.assertLess(self.shaft.intersect(head).Volume(), 1.e-6)

    def test_torsion_and_fatigue(self):
        i = len(C.ROWS)
        try:
            stats = C.core()
            proof = [r for r in C.ROWS[i:] if r[1] == "drive shaft"]
            self.assertEqual({r[0] for r in proof}, {"LC4", "fatigue"})
            for row in proof:
                self.assertGreater(row[-2], row[-1])
            # Compare against the previous 23/14 section over the same span.
            self.assertGreaterEqual(W.SH_D**4 - W.SH_BORE**4, 23**4 - 14**4)
            self.assertGreaterEqual(stats['GJ'], 4328.)
            self.assertAlmostEqual(math.degrees(C.T_PEAK / stats['GJ']), stats['windup'])
        finally:
            del C.ROWS[i:]

    def test_screw_mass_counts_shank_through_washer(self):
        for d, length, grip in ((4, 12, 4.2), (3, 20, 12.5)):
            for washer in (False, True):
                with self.subTest(d=d, washer=washer):
                    t = B.kernel.WASHER[d][2] if washer else 0.
                    parts = {n: B.Part(n, B.box(-8, 8, -8, 8, lo, hi), "base", "alu", rho="al7075")
                             for n, lo, hi in (("cap", 0., grip), ("base", -10., 0.))}
                    joint = B.Joint("bolt", d, (0, 0, grip), (0, 0, -1), ["cap", "base"],
                                    washer=washer, L=length-t)
                    fast = {p.name: p for p in B.kernel.apply_joints(parts, [joint])}
                    self.assertAlmostEqual(joint.info["engagement"], length-t-grip)
                    self.assertAlmostEqual(fast["bolt"].mass, B.kernel.screw_mass("SHCS", d, length), places=10)
                    self.assertEqual("bolt_washer" in fast, washer)

    def test_washer_mass(self):
        for d in B.kernel.WASHER:
            with self.subTest(d=d):
                solid = B.kernel.washer_solid(d, (0, 0, 0), (0, 1, 0))
                self.assertAlmostEqual(B.kernel.washer_mass(d),
                                       solid.Volume() * B.kernel.RHO['steel'], places=10)


if __name__ == '__main__':
    unittest.main()
