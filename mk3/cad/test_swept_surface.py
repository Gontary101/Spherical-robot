"""Conservative errors for the continuous moving-clearance proof."""
import unittest
from unittest.mock import patch

import sweep as W


class SurfaceTests(unittest.TestCase):
    def test_keep_actual_error_on_a_good_mesh(self):
        with patch.object(W, 'surface', return_value=('v', 'f', .012)), patch.object(W, 'tri') as refine:
            self.assertEqual(W.swept_surface('part'), ('v', 'f', .012))
            refine.assert_not_called()

    def test_replace_coarse_triangles_before_claiming_the_bound(self):
        with patch.object(W, 'surface', return_value=('old', 'old', .32125)), \
                patch.object(W, 'tri', return_value=('fine', 'faces')) as refine:
            self.assertEqual(W.swept_surface('part'), ('fine', 'faces', W.TOL))
            refine.assert_called_once_with('part', W.TOL)

    def test_a_failed_refinement_must_stop_the_proof(self):
        with patch.object(W, 'surface', return_value=('v', 'f', .32125)), \
                patch.object(W, 'tri', side_effect=RuntimeError('off tolerance')):
            with self.assertRaisesRegex(RuntimeError, 'off tolerance'):
                W.swept_surface('part')


if __name__ == '__main__':
    unittest.main()
