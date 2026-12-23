"""Geometry invariants and exact stress-envelope checks for Mk3."""
import math
import unittest

import numpy as np
import body as B
import scan_deck
import probe_rim


class LoadPaths(unittest.TestCase):
    def test_arch_pocket_ligaments(self):
        for a in B.RIM_AT_ARCH:
            pocket = B.nut_at(a, B.R_RIM_NUT, B.YP, .1)
            radii = [math.hypot(v.X, v.Z) for v in pocket.Vertices()]
            self.assertGreaterEqual(B.R_FLANGE[1] - max(radii), 1.2)
            # Reverse triangle inequality also covers minima between vertices.
            self.assertGreaterEqual(B.R_RIM_NUT - 3.275 - (B.R_FLANGE[0] + 1), 1.2)

    def test_plate_boss(self):
        r, h = B.RIM_BOSS
        boss = B.nut_boss()
        self.assertTrue(boss.isValid())
        self.assertAlmostEqual(boss.BoundingBox().xlen, 2 * (r + h), places=4)
        self.assertAlmostEqual(boss.BoundingBox().ymin, B.YP - h, places=5)
        self.assertGreaterEqual(r - 3.275, 1.)
        self.assertGreaterEqual(B.R_SCREW - r - h - B.R_FLANGE[0], .39)
        self.assertAlmostEqual(B.T_WEB + h - B.H_NUT, 1.)
        # Disk radius at height v above the land is r+h-sqrt(h²-v²).
        v = math.pi * (h*(r+h)**2 - math.pi/2*(r+h)*h**2 + 2*h**3/3)
        self.assertAlmostEqual(boss.Volume(), v, places=5)

    def test_lower_backing(self):
        rear = B.rear_backing()
        self.assertTrue(rear.isValid())
        self.assertEqual(len(rear.Solids()), 1)
        self.assertAlmostEqual(rear.BoundingBox().ymin, B.YP - B.H_BACKING, places=5)
        for a in B.RIM_AT_PLATE:
            h, length = B.plate_seat(a)
            inner = B.YP - h
            self.assertAlmostEqual(length - (B.YO - inner - B.H_NUT), 1.5)
            if a > 180:
                land = B.at_polar(a, B.R_SCREW, 4., inner, B.YP)
                self.assertLess(land.cut(rear).Volume(), 1.e-6, msg=f"seat at {a} deg")
                self.assertAlmostEqual(B.T_WEB + h - B.H_NUT, 3.)
            else:
                self.assertEqual((h, length), (1.3, 6))
        # Only the material projecting beyond the web must clear the lug
        # and the full path of its bush as the rear segment is withdrawn.
        added = rear.intersect(B.box(-300, 0, 50, B.YP, -300, 0))
        a, r, u = B.PANEL_AT[0]
        lug = B.at_polar(a, r, 6.2, 48, B.YP - .1)
        w, (x, z) = B.R_BUSH + .3, B.pxz(r, a)
        slot = B.at_polar(a, r, w, 51, 66).fuse(
            B.rot_y(B.box(-25, 0, 51, 66, -w, w), -u).translate(B.Vector(x, 0, z)))
        self.assertGreater(added.distance(lug), 8.)
        self.assertGreater(added.distance(slot), 1.)

    def test_strip_track(self):
        self.assertEqual(B.STRIP[0], B.R_RIM[2] + 2.)
        self.assertGreaterEqual(B.R_RIM[-1] - B.STRIP[1], .5)
        self.assertAlmostEqual(B.strip().BoundingBox().ymax, B.YO - B.T_LIP - .1, places=5)

    def test_rails(self):
        deck = B.deck()
        self.assertTrue(deck.isValid())
        self.assertEqual(len(deck.Solids()), 1)
        self.assertAlmostEqual(deck.BoundingBox().xlen, 300., places=4)
        self.assertAlmostEqual(deck.Volume(), 138597.9264, places=2)
        for x in B.DECK_X:
            for side in (-1, 1):
                hole = B.cyl(1.65, (x, side * B.YP, -79), (x, side * (B.YP - B.RAIL), -79))
                self.assertAlmostEqual(deck.intersect(hole).Volume(), hole.Volume(), places=4)

    def test_tap_stops_at_first_rail(self):
        parts = {"deck": B.Part("deck", B.deck(), "base", "alu_dark", rho="al7075")}
        joints = []
        for side, sign in zip("LR", (1, -1)):
            name = "plate_" + side
            limits = sorted([sign * B.YP, sign * B.YO])
            parts[name] = B.Part(name, B.box(-155, 155, *limits, -100, -60), "base", "alu_dark", rho="al")
            for i, x in enumerate(B.DECK_X):
                joints.append(B.Joint(f"deck_screw_{side}{i}", 4, (x, sign * B.YO, -79.), (0, -sign, 0),
                                      [name, "deck"], **B.DECK_BOLT))
        fast = B.kernel.apply_joints(parts, joints)
        self.assertEqual(len(fast), 14)
        for bolt in fast:
            self.assertEqual(bolt.spec["grade"], "10.9")
            self.assertEqual(bolt.spec["torque_Nm"], 2.9)
        for j in joints:
            self.assertTrue(j.info["through_tapped"])
            self.assertEqual(j.info["engagement"], 7.)
            self.assertEqual(j.info["tapped_depth"], 7.)
        self.assertAlmostEqual(parts["deck"].shape.Volume(), 137759.73377, places=2)

    def test_combined_screw_stress(self):
        vm = scan_deck.D.bolt_vm
        self.assertAlmostEqual(vm(100., -50., 0., 2.), 100. / 8.78)
        self.assertAlmostEqual(vm(0., 0., 100., 2.), math.sqrt(3) * 200. / 8.78)
        np.testing.assert_allclose(vm(10., np.array([10., 20.]), np.array([0., 4.]), 1.5),
                                   np.array([25., math.sqrt(40.**2 + 3 * 6.**2)]) / 8.78)

    def test_load_mapping(self):
        old = [(252., 261., 1., .1), (262., 274., 1., .1), (280., 286., 2., .1)]
        new = [(263., 273., 1., .1), (252., 260., 1., .1)]
        raw = [[1., 2., 0.], [0., 0., 0.]]
        np.testing.assert_equal(probe_rim.regrid(new, old, raw), [[2., 1.], [0., 0.]])
        for bad in (new[1:], new + new, [(251., 275., 1., .1)]):
            with self.assertRaises(ValueError):
                probe_rim.regrid(bad, old, raw)

    def test_peak_matches_direct(self):
        rng = np.random.default_rng(591)
        for n in (3, 73):
            W = rng.normal(size=(8, n))
            W[6] = 2 * W[2]
            response = rng.normal(size=(1031, 4, 6, 8))
            response[123] *= 50.
            def stress(ids, loads):
                return np.linalg.norm(response[ids] @ loads, axis=2).max(1)
            ids = np.arange(len(response))
            direct = stress(ids, W)
            p, i, j = scan_deck.peak(stress, ids, W)
            self.assertAlmostEqual(p, direct.max())
            self.assertAlmostEqual(p, direct[i, j])


if __name__ == "__main__":
    unittest.main()
