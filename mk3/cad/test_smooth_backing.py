"""Direct geometry and analytical bounds for the rear PA12 support."""
import math
import unittest

import numpy as np
from OCP.gp import gp_Pnt, gp_Vec

import body as B
import mesher
import smooth_backing as S


class Smooth(unittest.TestCase):
    def setUp(self):
        self.end = 180. - B.A_RIM
        self.s = S.surface(B.R_FLANGE, B.YP, B.H_BACKING, self.end)

    def test_exact_profile_and_continuity(self):
        self.assertTrue(self.s.IsCNu(1) and self.s.IsCNv(1))
        lo, root = B.R_FLANGE
        du, dv = self.s.UKnot(2), self.s.VKnot(2)
        h = lambda t: t * t * (3. - 2. * t)
        for u in np.r_[np.linspace(0., du, 9), du + np.linspace(0., 1., 15)]:
            p = max(0., u - du)
            radius = (lo + (root - lo) * u / du if u < du else
                      np.array([root, 242., 245., 250.]) @ np.array(
                          [math.comb(3, j) * p ** j * (1.-p) ** (3-j) for j in range(4)]))
            for v in np.r_[np.linspace(0., dv, 17), dv + np.linspace(0., 1., 17)]:
                x, y, z = self.s.Value(u, v).Coord()
                self.assertAlmostEqual(math.hypot(x, z), radius, places=9)
                self.assertAlmostEqual(y, B.YP - B.H_BACKING * (1. - h(p)) * h(min(1., v / dv)), places=9)
                q, a, b = gp_Pnt(), gp_Vec(), gp_Vec()
                self.s.D1(u, v, q, a, b)
                self.assertGreater(a.Crossed(b).Magnitude(), 1.)
                if u <= du or u >= du + 1. - 1.e-10:
                    self.assertAlmostEqual(a.Y(), 0., places=9)
                if v == 0. or v >= dv:
                    self.assertAlmostEqual(b.Y(), 0., places=9)

    def test_containment_in_previous_support(self):
        # x = r sin(theta - 197.5) on the new face. On the first circular
        # span, theta'(v) >= 2 sin(half-angle) for normalized v in [0,1].
        # Thus x >= p + q*v. Subtract the old tangent controls [0,2,3,5].
        # Strictly positive Bernstein coefficients prove dominance everywhere.
        lo = B.R_FLANGE[0]
        p = lo * math.sin(math.radians(S.START - 197.5))
        q = lo * 2. * math.sin(math.radians(S.FULL - S.START) / 2.) * math.cos(math.radians(S.FULL - 197.5))
        self.assertGreater((p + q * np.arange(4) / 3. - [0., 2., 3., 5.]).min(), 0.)
        self.assertLess(self.end - 197.5, 90.)
        # h(v) is monotone, so the new angular factor is at most the old.
        # Multiplying by the radial factor is bounded by the previous min.

    def test_full_lands_and_no_slivers(self):
        self.assertFalse(mesher.slivers(B.rear_backing()))
        for a in B.RIM_AT_PLATE:
            if a <= 180.:
                continue
            margins = [B.R_SCREW - B.R_FLANGE[0], B.R_FLANGE[1] - B.R_SCREW,
                       B.R_SCREW * math.sin(math.radians(a - S.FULL)),
                       B.R_SCREW * math.sin(math.radians(self.end - a))]
            self.assertGreaterEqual(min(margins), 4.)
