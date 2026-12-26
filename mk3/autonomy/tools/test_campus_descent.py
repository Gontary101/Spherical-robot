"""Geometry and scope checks for a rear tip supporting reverse braking."""
from types import SimpleNamespace
import unittest

import numpy as np

from campus_descent import climb, observe, play, profile


class ReverseSupport(unittest.TestCase):
    def test_shelf(self):
        def shelf(x, y):
            # Monotone height. Local grade falls to .02 for 100 mm.
            return .24*x + .22*np.clip(-x-.42, 0., .10)
        shelf.steps = lambda x, y: np.zeros_like(x)
        before = observe(shelf, .161, False)
        after = observe(shelf, .161, True)
        self.assertEqual(before.up, [False, True])
        self.assertEqual(after.up, [False, False])
        self.assertEqual(after.descent_guard, dict(checks=1, veto_samples=1))
        self.assertTrue(observe(shelf, .161, True, speed=.4).up[1])
        self.assertTrue(observe(shelf, .24, True).up[1])
        self.assertEqual(observe(shelf, .161, True, direction=1).up,
                         observe(shelf, .161, False, direction=1).up)

    def test_real_steps(self):
        # No tyre confirmation. Include a broadened step that a rule
        # based only on the net rise over 80 mm would miss.
        for grade, height, span in ((.161, .014, 0.), (.25, .018, .04), (.30, .020, .06)):
            with self.subTest(grade=grade, height=height):
                field = profile(grade, .47, height, spread=span, blind=True)
                self.assertTrue(observe(field, grade, False).up[1])
                self.assertTrue(observe(field, grade, True).up[1])

    def test_drop_onto_a_flatter_surface(self):
        for drop in (.012, .025, .050, .070):
            field = profile(.161, .47, -drop, flatten=True, blind=True)
            a, b = [observe(field, .161, active) for active in (False, True)]
            self.assertEqual(a.up, b.up)
            self.assertEqual(a.dist, b.dist)
            if drop >= .050:
                self.assertIsNotNone(b.dist)

    def test_option(self):
        job = play.Play.__new__(play.Play)
        job.full = False
        with self.assertRaises(ValueError):
            job.enable_reverse_support()
        job.full = True
        foot = climb.Footing()
        job.sim = SimpleNamespace(t=2., ll=SimpleNamespace(foot=foot))
        job.stage = SimpleNamespace(log=[])
        job.enable_reverse_support()
        job.enable_reverse_support()
        foot.reset()
        self.assertEqual(job.stage.log, [dict(event="reverse support", t=2., checks=0, veto_samples=0)])
        self.assertIs(job.stage.log[0], foot.descent_guard)
        self.assertFalse(hasattr(climb.Footing(), "descent_guard"))
