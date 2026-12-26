"""Preserve rear support, sign, speed and map corroboration."""
import unittest

from campus_roller import field_for, observe


class FrontRoller(unittest.TestCase):
    def test_smeared_lip(self):
        for skew in (-.45, 0., .45):
            field = field_for(0., 0., .023, .12, skew)
            a, b = [observe(field, 0., active) for active in (False, True)]
            self.assertEqual(a.up, [False, False])
            self.assertEqual(b.up, [True, False])
            self.assertEqual(b.roller_guard, dict(checks=1, lift_samples=1))
            self.assertEqual((a.zt, a.dist, a.low), (b.zt, b.dist, b.low))
            self.assertFalse(hasattr(a, "roller_guard"))
            b.reset()
            self.assertEqual(b.roller_guard["lift_samples"], 1)

    def test_scope(self):
        field = field_for(0., 0., .023, .12, 0.)
        for extra in [dict(speed=.31), dict(speed=0.), dict(direction=-1), dict(felt=True), dict(fast=True)]:
            with self.subTest(extra=extra):
                pair = [observe(field, 0., option, **extra) for option in (False, True)]
                self.assertEqual(pair[0].up, pair[1].up)
                self.assertEqual(pair[1].roller_guard["lift_samples"], 0)

    def test_negative_controls(self):
        for rise, blind in ((.023, True), (-.023, False), (.008, False), (0., False)):
            field = field_for(0., 0., rise, .12, 0., blind)
            self.assertFalse(observe(field, 0., True).up[0])
        del field.steps
        self.assertFalse(observe(field, 0., True).up[0])

    def test_original_lift(self):
        field = field_for(0., .04, .023, 0., 0., blind=True)
        a, b = [observe(field, 0., option) for option in (False, True)]
        self.assertTrue(a.up[0] and b.up[0])
        self.assertEqual(b.roller_guard["lift_samples"], 0)


if __name__ == "__main__":
    unittest.main()
