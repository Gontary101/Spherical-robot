"""Regression of the M4 snout stack, housing material and load assumptions."""
from dataclasses import replace
import math
import unittest

from snout_joint import HOUSING_SHEAR, OUTPUT_SHEAR, TIGHTENING_FACTOR, SnoutJoint


class ThreadTests(unittest.TestCase):
    def setUp(self):
        self.joint = SnoutJoint(length=16, flange=6, plate=5, max_engage=6, torque=2.9)

    def test_engagement_tracks_both_members_and_length(self):
        j = self.joint
        self.assertEqual(j.engagement, 5.)
        for changes in (dict(plate=5.5), dict(flange=6.5), dict(length=15.5)):
            self.assertEqual(replace(j, **changes).engagement, 4.5)
        self.assertEqual(replace(j, max_engage=7).area(), j.area())

    def test_invalid_stacks(self):
        for changes in (dict(length=11), dict(length=17), dict(length=18), dict(plate=math.nan),
                        dict(flange=-1), dict(diameter=5), dict(grade="8.8"), dict(torque=0)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replace(self.joint, **changes)
        for kwargs in (dict(lost=-.1), dict(lost=5.), dict(nut_factor=0),
                       dict(fraction=1.01), dict(fraction=-.01), dict(fraction=math.nan)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                self.joint.evaluate(1., **kwargs)

    def test_same_housing_at_tightening_and_impact(self):
        self.assertEqual(HOUSING_SHEAR, .6*170)
        self.assertEqual(OUTPUT_SHEAR, .6*276)
        j = self.joint
        load = j.evaluate(4455.8)  # 0.22 m at y=130 in the b30959c log
        self.assertAlmostEqual(load.preload, 3625.)
        self.assertAlmostEqual(load.capacity, math.pi*.75*4*5*102)
        self.assertGreater(load.capacity/load.preload, TIGHTENING_FACTOR)
        self.assertAlmostEqual(load.capacity/load.load, 1.07874, places=5)
        weak = j.evaluate(4455.8, lost=.5)
        self.assertLess(weak.capacity/weak.load, 1.)
        self.assertLess(weak.capacity/weak.preload, TIGHTENING_FACTOR)
        high = j.evaluate(0, nut_factor=.18)
        self.assertLess(high.capacity/high.preload, TIGHTENING_FACTOR)

    def test_stiffness_and_separation(self):
        j = self.joint
        self.assertEqual(j.evaluate(4455.8, fraction=.10).load, 4455.8)
        self.assertAlmostEqual(j.evaluate(4455.8, fraction=.20).load, 3625+.20*4455.8)
        self.assertGreater(j.evaluate(4455.8, fraction=.30).load, j.area()*HOUSING_SHEAR)

    def test_fixed_preload_does_not_scale_with_impact(self):
        j = self.joint
        for c in (0., .1, .3, 1.):
            for q in (1000., 4455.8):
                r = j.evaluate(q, fraction=c)
                force_at_limit = r.impact_limit(12000.)
                critical_q = q * force_at_limit / 12000.
                self.assertAlmostEqual(j.evaluate(critical_q, fraction=c).load, r.capacity)
        self.assertTrue(math.isinf(j.evaluate(0.).impact_limit(12000.)))
        self.assertEqual(j.evaluate(0., lost=2.).impact_limit(12000.), 0.)


if __name__ == "__main__":
    unittest.main()
