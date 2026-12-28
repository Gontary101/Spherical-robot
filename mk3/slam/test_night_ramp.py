"""Small geometry and timing tests for the dock recording checker."""
import unittest

import numpy as np

from check_night_ramp import descent


class Ramp(unittest.TestCase):
    def setUp(self):
        self.rows = np.zeros((8, 15))
        self.rows[:, 0] = np.arange(8) * .1
        self.rows[:, 3] = 59.
        self.rows[:, 4] = [-38.1, -37.9, -37.8, -37.6, -36., -33., -31., -30.8]
        self.rows[:, 5] = [9., .45, .6, .9, .4, .5, .61, 9.]
        self.rows[:, 7] = .45
        self.rows[3, 7] = .49

    def test_downhill_pass(self):
        q, = descent(self.rows)['runs']
        self.assertEqual(q['samples'], 6)
        self.assertAlmostEqual(q['peak_s'], .3)
        self.assertEqual(q['command_m_s'], .49)
        self.assertAlmostEqual(q['mean_increase_m_s2'], 2.25)
        self.assertEqual((q['peak_burst_samples'], q['n_above_half_m_s'], q['n_bursts']), (2, 3, 2))

    def test_ascent_and_off_ramp_are_excluded(self):
        self.assertFalse(descent(self.rows[::-1])['runs'])
        self.rows[:, 3] = 57.99
        self.assertFalse(descent(self.rows)['runs'])

    def test_partial_pass_is_excluded(self):
        self.assertFalse(descent(self.rows[1:])['runs'])
        self.assertFalse(descent(self.rows[:-1])['runs'])

    def test_pass_under_half(self):
        self.rows[:, 5] = np.arange(8) * .01
        q, = descent(self.rows)['runs']
        self.assertEqual(q['n_above_half_m_s'], 0)


if __name__ == '__main__':
    unittest.main()
