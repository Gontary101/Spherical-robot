"""Wheel pole cover. Test the final countersunk stack, including the PA12."""
import math
import unittest

import checks
import calc_wheel as CW
import wheel as W
from base import kernel, cone


class TestCover(unittest.TestCase):
    def test_projected_seat(self):
        preload, pressure = CW.cap_joint()
        self.assertAlmostEqual(preload, 300.)
        self.assertLessEqual(pressure * 1.5, min(CW.SY["pc"], CW.SY["pa12"]))
        self.assertLessEqual(pressure, 30.)

    def test_countersink(self):
        n = W.dirv(W.B_SCR, 0)
        seat = n * (W.RO - .05)
        ring = W.white_ring()
        cap = W.cap()
        foam = W.plug()
        self.assertFalse(checks.mesher.slivers(ring))
        self.assertTrue(all(q.isValid() and len(q.Solids()) == 1
                            for q in (cap, ring, foam)))
        self.assertLess(cap.intersect(foam).Volume(), 1.e-7)
        self.assertLess(cap.intersect(ring).Volume(), 1.e-7)
        head = kernel.screw_solid("FHCS", 4, 12, seat, -n)
        self.assertLess(head.intersect(ring).Volume(), 1.e-7)
        dk, d = kernel.FHCS[4][0], kernel.CLEAR[4]
        drill = cone(dk/2 + .2, d/2, seat + .01*n, seat - ((dk-d)/2 + .2)*n)
        self.assertLess(drill.intersect(ring).Volume(), 1.e-7)
        self.assertGreater(drill.intersect(cap).Volume(), 1.)
        self.assertGreater(W.T_CAP - .05, .8)
        # The countersink still has PC to either side of the hole at the trim.
        self.assertGreater(W.RO * math.sin(math.radians(W.B_CAP - W.B_SCR))
                           - (dk/2 + .2), 2.)
