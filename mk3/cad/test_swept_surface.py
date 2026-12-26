"""Conservative errors for the continuous moving-clearance proof."""
import unittest
from unittest.mock import patch

import numpy as np
import sweep as W


V = np.array([[0., 0., 0.], [1., 0., 0.], [0., 0., 1.]])
F = np.array([[0, 1, 2]])


class SurfaceTests(unittest.TestCase):
    def setUp(self):
        W.ERR.clear()
        self.a = W.Body('moving', V, F, .012, shape='arm solid')
        self.b = W.Body('fixed', V, F, .32125, shape='base solid')
        self.other = W.Body('other', V, F, .49, shape='other solid')
        self.arms = {1: [self.a], -1: []}
        self.base = [self.b, self.other]

    def rows(self, success):
        return ([(1.1 if success else .86, 'moving', 'fixed', [12.], success)], [4., ''])

    def test_sufficient_coarse_bounds_need_no_refinement(self):
        with patch.object(W, '_against_body', return_value=self.rows(True)) as sweep, patch.object(W, 'tri') as refine:
            self.assertEqual(W.against_body(self.arms, self.base, set()), self.rows(True))
            self.assertEqual(sweep.call_count, 1)
            refine.assert_not_called()
            self.assertEqual(self.b.err, .32125)

    def test_repeat_the_complete_search_including_the_radial_prune(self):
        fine = V.copy() + [0., .05, 0.]
        with patch.object(W, '_against_body', side_effect=[self.rows(False), self.rows(True)]) as sweep, \
                patch.object(W, 'tri', return_value=(fine, F)) as refine:
            self.assertEqual(W.against_body(self.arms, self.base + [], set()), self.rows(True))
            self.assertEqual(sweep.call_count, 2)
            refine.assert_called_once_with('base solid', W.TOL)
            self.assertIs(self.base[0].V, fine)
            self.assertEqual(self.base[0].err, W.TOL)
            self.assertEqual(self.base[0].y, (.05, .05))
            self.assertEqual(W.ERR['fixed'], W.TOL)
            self.assertEqual(self.a.err, .012)
            self.assertEqual(self.other.err, .49)

    def test_a_real_violation_is_still_a_failure(self):
        with patch.object(W, '_against_body', return_value=self.rows(False)) as sweep, \
                patch.object(W, 'tri', return_value=(V, F)):
            self.assertEqual(W.against_body(self.arms, self.base, set()), self.rows(False))
            self.assertEqual(sweep.call_count, 2)

    def test_a_failed_refinement_must_stop_the_proof(self):
        with patch.object(W, '_against_body', return_value=self.rows(False)), \
                patch.object(W, 'tri', side_effect=RuntimeError('off tolerance')):
            with self.assertRaisesRegex(RuntimeError, 'off tolerance'):
                W.against_body(self.arms, self.base, set())
            self.assertEqual(self.b.err, .32125)
            self.assertEqual(W.ERR['fixed'], .32125)

    def test_revolved_envelope_keeps_its_own_error(self):
        envelope = W.Body('envelope', V, F, .49)
        with patch.object(W, 'tri') as refine:
            W.refine(envelope)
            refine.assert_not_called()
        self.assertEqual(envelope.err, .49)

    def test_y_prune_accounts_for_both_errors(self):
        b = W.Body('second', V + [0., W.NEED+.6, 0.], F, .4)
        self.assertIsNotNone(W.near(self.b, b))
        self.assertIsNone(W.near(self.a, b))


if __name__ == '__main__':
    unittest.main()
