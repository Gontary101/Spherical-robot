"""Small-roughness support checks with a deliberately misleading planner map."""
import unittest

import numpy as np

from campus_paved import observe, plane


def wave(x, y):
    # The grade never changes sign, although the paving detector fires.
    return .20*x + .0045*np.sin(x*2*np.pi/.16)


wave.steps = lambda x, y: np.full_like(x, .0001)


class Paved(unittest.TestCase):
    def test_wave(self):
        before, after = [observe(wave, .2, active) for active in (False, True)]
        self.assertEqual(before.up, [False, True])
        self.assertEqual(after.up, [False, False])
        self.assertEqual(after.descent_guard["paved_vetoes"], 1)
        for option in (dict(felt=True), dict(speed=.31), dict(direction=1), dict(paved=False)):
            a, b = [observe(wave, .20, active, **option) for active in (False, True)]
            self.assertEqual(a.up, b.up)
            self.assertEqual(b.descent_guard["paved_vetoes"], 0)

    def test_broadened_step_even_when_understated(self):
        fired = 0
        for rise in (.009, .012, .015, .020, .030):
            for width in (0., .04, .08, .12):
                for skew in (-.45, 0., .45):
                    field = plane(.25, .04, rise, width, skew, "weak", 0., False)
                    a, b = [observe(field, .25, active) for active in (False, True)]
                    self.assertEqual(a.up, b.up)
                    self.assertEqual(b.descent_guard["paved_vetoes"], 0)
                    fired += int(a.up[1])
        self.assertGreater(fired, 0)
