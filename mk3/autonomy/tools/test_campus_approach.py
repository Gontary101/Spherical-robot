"""Mechanisms and exclusions of the slow roller approach option."""
import unittest

from campus_approach import field_for, observe


class Approach(unittest.TestCase):
    def test_sweep_speed(self):
        field = field_for(0., .04, .010, .08, 0.)
        # Same map and drive speed. Turning sweeps the leading tip faster.
        self.assertFalse(observe(field, 0., False, yaw_rate=.5).up[0])
        self.assertFalse(observe(field, 0., True, yaw_rate=0.).up[0])
        for yaw in (.5, -.5):
            foot = observe(field, 0., True, yaw_rate=yaw)
            self.assertEqual(foot.up, [True, False])
            self.assertEqual(foot.approach_guard, dict(checks=1, lift_samples=1))
            foot.reset()
            self.assertEqual(foot.approach_guard["lift_samples"], 1)

    def test_preserve_other_support(self):
        field = field_for(0., .04, .010, .08, 0.)
        for extra in [dict(speed=.31), dict(speed=0.), dict(direction=-1), dict(felt=True),
                      dict(fast=True), dict(high=True)]:
            with self.subTest(extra=extra):
                a, b = [observe(field, 0., guard, yaw_rate=.5, **extra) for guard in (False, True)]
                self.assertEqual(a.up, b.up)
                self.assertEqual(b.approach_guard["lift_samples"], 0)

    def test_corroboration_and_sign(self):
        for rise, blind in ((-.010, False), (.005, False), (0., False), (.010, True)):
            field = field_for(0., .04, rise, .08, 0., blind)
            self.assertFalse(observe(field, 0., True, yaw_rate=.5).up[0])
        del field.steps
        self.assertFalse(observe(field, 0., True, yaw_rate=.5).up[0])


if __name__ == "__main__":
    unittest.main()
