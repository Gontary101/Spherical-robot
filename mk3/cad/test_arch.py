"""Geometry and load paths for the one-piece side plates. No hardware evidence."""
import math
import unittest

import numpy as np

import body as B
import checks
import probe_arch as P


def check_assembly(parts, joints, links):
    """Check a complete build after all three modules have drilled their holes."""
    pieces = {p.name: p for p in parts}
    by_name = {j.name: j for j in joints}
    assert not any(n.startswith(("rim_arch_", "arch_screw_")) for n in pieces)
    assert all(a in pieces and b in pieces for a, b, *_ in links)
    assert not checks.joint_problems(joints)
    for side, sign, panel in (("L", 1, "R"), ("R", -1, "F")):
        name = f"plate_{side}"
        plate = pieces[name]
        assert plate.rho == "al7075" and plate.shape.isValid() and len(plate.shape.Solids()) == 1
        assert not checks.mesher.slivers(plate.shape)
        for i, angle in enumerate(B.RIM_AT_ARCH):
            j = by_name[f"rim_screw_{side}{i}"]
            sector = sum(angle > cut for cut in B.RIM_CUTS)
            assert j.members == [name, f"plate_rim_{side}{sector}", f"rim_nut{i}_{side}"]
            assert (j.head, j.d, j.info["L"], j.T) == ("BHCS", 3, 6, .3)
            assert j.info["engagement"] == B.H_NUT and j.info["grip"] == 4.2
            x, z = B.pxz(B.R_RIM_NUT, angle)
            np.testing.assert_allclose(j.seat, (sign*x, sign*66, z))
            np.testing.assert_allclose(j.n, (0, -sign, 0))
            # Sweep a 6 mm diameter head along the full straight tool path.
            sweep = B.at_polar(angle, B.R_RIM_NUT, 3., 66., 130.)
            assert plate.shape.intersect(sweep if sign > 0 else B.c2(sweep)).Volume() < 1.e-6, j.name
        for i in (1, 2):
            j = by_name[f"panel_screw_{panel}{i}"]
            assert j.members == [name, f"panel_bush{i}_{panel}", f"belt_panel_{panel}"]
            assert (j.info["L"], j.info["grip"], j.info["engagement"]) == (25, 20.1, 4.9)
            assert j.seat[1] == sign * 80
        for i in range(4):
            j = by_name[f"pack_m4_{side}{i}"]
            assert (j.end, j.info["tapped_in"], j.info["through_tapped"]) == ("tap", name, True)
            assert (j.info["L"], j.info["grip"], j.info["engagement"]) == (12, 4.2, 7.)
            assert j.washer and j.name + "_pem" not in pieces
            assert (j.grade, j.T) == ("10.9", 2.7)
            assert j.members == [f"pack_floor_{side}", name]
            assert pieces[j.members[0]].rho == "al7075"
            # Verify the full annular load path in the actual drilled stack.
            x, _, z = j.seat
            for n, u, v in ((j.members[0], B.YO, B.YO + B.H_LUG), (name, B.YO - .1, B.YO)):
                span = B.tube(B.kernel.CLEAR[4]/2, B.kernel.WASHER[4][1]/2, (x, sign*u, z), (x, sign*v, z))
                assert abs(span.cut(pieces[n].shape).Volume()) < 1.e-5, (n, j.name)
            for n in ("pack_frame", "pack_bond", "pack_insulation"):
                assert B._pack(side)(f"{n}_{side}")


class TestArch(unittest.TestCase):
    def test_pack_washer(self):
        self.assertTrue(B.PACK_M4["washer"])
        pre = B.PACK_PRE_TARGET
        # The approximate dry nut factor cannot qualify a retained preload.
        self.assertLess(B.PACK_M4["T"] * 1e3 / (.2 * 4), B.PACK_PRE_MIN)
        area = math.pi / 4 * (B.kernel.WASHER[4][1]**2 - B.kernel.CLEAR[4]**2)
        self.assertLessEqual(B.PACK_PRE_MIN, pre)
        self.assertLessEqual(pre, B.PACK_PRE_MAX)
        self.assertLessEqual(1.5 * B.PACK_PRE_MAX / area, P.D.C.SY["plate7075"])
        self.assertAlmostEqual(B.PACK_M4["L"] - B.H_LUG, B.YO - B.YP + B.PACK_LAND)

    def test_section(self):
        q = B._arch()
        self.assertTrue(q.isValid())
        self.assertEqual(len(q.Solids()), 1)
        self.assertFalse(checks.mesher.slivers(q))
        # Open at every M3 head. Solid webs over all three spokes and
        # under both M4 lands. No hidden cavity crosses a screw axis.
        for r, angles, thickness in ((B.R_RIM_NUT, B.RIM_AT_ARCH, 1.),
                                     (B.R_ARCH, (48.52, 90., 131.48), B.H_CROWN),
                                     (235., (150., 165.), 15.)):
            for a in angles:
                x, z = B.pxz(r, a)
                spans = B.kernel.ray_intervals(q, (x, B.YO, z), (0, 1, 0))
                np.testing.assert_allclose(spans, [(0., thickness)], atol=1e-6)
        self.assertGreaterEqual(B.R_RIM_NUT - (B.R_ARCH - B.W_ARCH/2 + B.T_ARCH)
                                - B.kernel.BHCS[3][0]/2 - .4, .24)

    def test_rib_pitch_and_tool_access(self):
        pockets = list(B.arch_pockets())
        self.assertGreater(len(pockets), 25)
        mm = math.pi * (B.R_ARCH - B.W_ARCH/2) / 180.
        for start, stop in pockets:
            self.assertGreater((stop - start)*mm, 2 * B.ARCH_MILL)
        # Account for the 3% change of width between the neutral line and
        # the inner wall. The two sides of the tool cut must never meet.
        for (_, end), (start, _) in zip(pockets, pockets[1:]):
            self.assertGreaterEqual((start - end)*mm, .97 * B.ARCH_RIB)
        for t in B.RIM_AT_ARCH:
            if B.ARCH_RISE[0] < t < B.ARCH_RISE[1]:
                [(a,b)] = [(a,b) for a,b in pockets if a<t<b]
                self.assertGreater(min(t-a,b-t)*mm, 3.)
        self.assertGreater(B.H_CROWN, B.H_ARCH)

    def test_machined_crown(self):
        shape = B.with_pack_lands(B.with_arch(B.side_plate()))
        self.assertTrue(shape.isValid())
        self.assertEqual(len(shape.Solids()), 1)
        self.assertEqual(checks.mesher.slivers(shape), [])

    def test_cases(self):
        for name in ("LC7", "LC7b"):
            cases = list(P.cases(name))
            self.assertEqual(len(cases), 2)
            for _, loads in cases:
                self.assertEqual(set(loads), {f"arm {i}" for i in range(6)})
                self.assertTrue(all(map(math.isfinite, loads.values())))
        for side in "LR":
            material = P.D.metal(f"plate_{side}")
            self.assertEqual(P.D.C.SY[material], 430.)
            self.assertIn(material, P.D.LIFE_AL)

    def test_arch_above_actuator_is_judged(self):
        for sign in (-1, 1):
            t = np.array([sign, sign, 1])
            x = sign * P.D.CP.C0[0]
            c = np.array([[x+40, sign*y, 0.] for y in (60.1, 64.999, 65.001, 75.)])
            np.testing.assert_array_equal(P.D.arm_mask(c, t), [False, False, True, True])


if __name__ == "__main__":
    import sys
    if "--assembly" in sys.argv:
        from assemble import build
        check_assembly(*build())
        print("Integral plates and fasteners passed the assembly checks")
    else:
        unittest.main()
