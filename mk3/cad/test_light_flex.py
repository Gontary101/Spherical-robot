"""Experimental fit and order-of-magnitude screens. No waiver of any room test."""
from itertools import combinations
from math import pi
import unittest

import body as B
import light_flex as H


def copper_radius(t):
    x, y = 12 - 12*t + 12*t*t, 12*t*(1-t)
    k = (x*12*(1-2*t)-y*(-12+24*t))/(x*x+y*y)**1.5
    return 1/max(1e-20,abs(k))


def estimates():
    """Assumptions in LED_FLEX.md. Strain is dimensionless, dimensions mm."""
    radius = min(copper_radius(i/10000) for i in range(10001))
    strain = .012/10 + .20/(110000*2*.55*.018)
    spring = 125000*.30*.15**3/(4*4**3)*.12
    stress = 1.5*125000*.15*.12/4**2
    ret = [2*H.STRAP_WIDTH*H.STRAP_THICK*((H.STRAP_INSTALLED+s)/H.STRAP_FREE-1) for s in (*H.STOP,0.)]
    f = 1+.00393*(80-20)
    rf, rw = f*.01724*2*.08/(.55*.018), f*.134*2*.95
    return radius, strain, spring, stress, ret, .37*(rf+rw+.10), .37**2*rf


class FlexTest(unittest.TestCase):
    def test_slides(self):
        for side in H.OUTLETS:
            for slide in (0., *H.STOP):
                q, _ = H.local(side,slide)
                for a,b in combinations(q,2):
                    self.assertLess(abs(q[a].intersect(q[b]).Volume()),1e-6,(side,slide,a,b))
                for i in ("0","1"):
                    for a,b in (("flex_contact"+i,"led_lead"),("flex_cover","led_lead"),
                                ("flex_return"+i,"led_lead"),("flex_return"+i,"flex_clamp")):
                        self.assertLess(q[a].distance(q[b]),1e-6,(side,slide,a,b))
                gap = q["led_lead"].distance(q["flex_clamp"])
                if slide in H.STOP:
                    self.assertLess(gap,1e-6)
                else:
                    self.assertGreater(gap,.039)
        self.assertAlmostEqual(H.PEG - H.SLOT[1] - H.PLAY,H.STOP[0])
        self.assertAlmostEqual(H.PEG - H.SLOT[0] + H.PLAY,H.STOP[1])

    def test_manufactured_parts(self):
        from clearance_copy import volume
        for side in H.OUTLETS:
            q, _ = H.local(side)
            outer, mass = H.moulded(q)
            contacts = [q["flex_contact"+i] for i in ("0", "1")]
            self.assertGreater(contacts[0].distance(contacts[1]), 0.)
            metal = sum(volume(c) for c in contacts)
            poly = volume(q["flex_clamp"])
            self.assertAlmostEqual(volume(outer), poly+metal, places=5)
            self.assertAlmostEqual(mass, poly*H.BUILD["flex_clamp"][3]+
                                   metal*H.BUILD["flex_contact"][3], places=9)
            # Check both directions. Equal volumes alone would miss a shift.
            tube = H._strip(side,225.,282.7,-.30,0.,2.).cut(
                H._strip(side,224.9,282.8,-.23,-.07,1.60))
            closed = q["flex_guide"].fuse(q["flex_guide_cap"]).clean()
            self.assertTrue(closed.isValid())
            self.assertEqual(len(closed.Solids()), 1)
            for a,b in ((tube,closed), (closed,tube)):
                self.assertLess(abs(volume(a.cut(b))), 1e-6, side)

    def test_feeds(self):
        kit = B.Kit()
        B.seams(kit)
        plate = B.side_plate()
        for side in H.OUTLETS:
            p = plate if side=="L" else B.c2(plate)
            cuts = kit.cut["plate_"+side]
            self.assertEqual(len(cuts),2)
            for tool in cuts:
                self.assertAlmostEqual(p.intersect(tool).Volume(),pi*.60**2*5,places=5)
            drilled = p.cut(*cuts)
            self.assertTrue(drilled.isValid())
            for part in kit.P:
                if part.name.endswith("_"+side) and part.name.startswith(("led_plug","flex_clamp","flex_ferrule")):
                    self.assertLess(abs(drilled.intersect(part.shape).Volume()),1e-6,part.name)

    def test_estimates(self):
        import ribbon
        self.assertEqual(ribbon.LIMITS, H.STOP)
        rad, eps, force, stress, ret, drop, watts = estimates()
        self.assertGreater(rad,10)
        self.assertLess(eps,.0015)
        self.assertGreater(force,.05)
        self.assertLess(stress,250.)
        self.assertGreater(min(ret),.035+.005)
        self.assertLessEqual(H.STRAP_INSTALLED+H.STOP[1],2*H.STRAP_FREE)
        self.assertGreater(219.8-H.STOP[1]-H.WIPE[0],.4)
        self.assertGreater(H.WIPE[1]-(219.8-H.STOP[0]),.4)
        self.assertGreater(H.SLOT[0]-H.SLOT_RADIUS-H.TAB_START-H.BOND,.15)
        self.assertGreater(H.PEG-H.PIN_RADIUS-H.TAB_START-H.BOND-H.STOP[1],.15)
        self.assertLess(max(ret)+.035,.20)
        self.assertLess(drop,.36)
        self.assertLess(watts,.05)


if __name__=="__main__":
    print(estimates(),flush=True)
    unittest.main()
