"""Cross-check the analytical input against the joint kernel with the real snout and drive."""
import unittest

import calc_wheel as cw
import iface as I
import wheel as W
from base import Part, box, kernel, rs04, RS04_FRONT


class SeatTests(unittest.TestCase):
    def test_stack_measured_from_solids(self):
        # Local slab at the drive mounting faces. No plate cutouts are required here.
        for sign, side in ((1, "L"), (-1, "R")):
            y0, y1 = sorted((sign*I.PL_IN, sign*I.PL_OUT))
            mount = Part("plate_"+side, box(-65,65,y0,y1,-65,65),"base","alu",rho="al7075")
            drive = rs04("drive_"+side, (0,sign*I.DRIVE_O,0), (0,sign,0), I.DRIVE_X[sign])
            snout = W.snout()
            if sign < 0:
                snout = snout.rotate((0,0,0),(1,0,0),180)
            flange = Part("snout_"+side, snout, "base","alu",rho="al7075")
            parts = {p.name:p for p in (flange,mount,drive)}
            joints = []
            for k in range(0,10,2):
                v = W.P3(53.,RS04_FRONT[k], W.Y0+W.FL_T)
                seat = (v.x, sign*v.y, sign*v.z)
                j = W.snout_screw(side,k,seat,(0,-sign,0))
                self.assertEqual((j.d,j.L,j.head,j.grade,j.T,j.max_engage),
                                 (4,16,"SHCS","10.9",2.9,6.))
                joints.append(j)
            fasteners = kernel.apply_joints(parts,joints)
            self.assertEqual(len(fasteners),5)
            for j in joints:
                self.assertEqual(j.info["grip"],11.)
                self.assertEqual(j.info["engagement"],W.SNOUT.engagement)
                self.assertEqual(j.info["tapped_in"],drive.name)
                self.assertEqual(j.info["seat"][1],71.*sign)

    def test_actual_calculation_rows(self):
        old = cw.ROWS[:]
        try:
            cw.ROWS.clear()
            cw.core()
            snout, = [r for r in cw.ROWS if r[1]=="M4 snout in RS04"]
            self.assertAlmostEqual(snout[3], 3625./W.SNOUT.area())
            self.assertEqual((snout[4],snout[7]), (102.,1.25))
            self.assertTrue(all(r[6] >= r[7] for r in cw.ROWS))
        finally:
            cw.ROWS[:] = old

    def test_independent_cold_panel(self):
        # Simultaneous y=130 mm, 39.7 kg, 0.20 m, turn 0 deg, 0 N rim.
        r = cw.snout_drop(10953.923783904382,5056.390203165846,0.)
        self.assertAlmostEqual(r.opening,4362.344947697282)
        self.assertAlmostEqual(r.capacity, W.SNOUT.area()*102)
        self.assertAlmostEqual(r.capacity/r.load,1.101847,places=6)


if __name__ == "__main__":
    unittest.main()
