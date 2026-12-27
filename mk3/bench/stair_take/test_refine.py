"""Regression tests for the short-window stair study."""
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare_inertias as study
import refine


class ShortWindows(unittest.TestCase):
    def test_isolated_and_edge_intervals(self):
        stamps = np.arange(10)*.000125
        y = np.array([True, True, False, False, False, True, False, True, True, True])
        r = refine.interval_stats(stamps, y, .000125)
        self.assertAlmostEqual(r['total_ms'], .75)
        self.assertAlmostEqual(r['longest_ms'], .375)
        np.testing.assert_allclose(r['spans_s'],
                                   [[0., .00025], [.000625, .00075], [.000875, .00125]])

    def test_support_maintained(self):
        t = np.arange(5) * .002
        self.assertEqual(refine.interval_stats(t, t < 0, .002),
                         {'total_ms': 0., 'longest_ms': 0., 'spans_s': []})

    def test_windows_align_with_updates(self):
        for start, end in refine.WINDOWS.values():
            self.assertLess(start, end)
            for t in (start, end):
                self.assertAlmostEqual(t / refine.DT, round(t / refine.DT))
        self.assertEqual(len(refine.WINDOWS)*len(refine.SPLITS), 36)

    def test_unknown_inertia_or_model(self):
        with self.assertRaisesRegex(ValueError, 'base model'):
            study.patched('stale', b'{}')
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)
            mass = path / 'mass.json'
            mass.write_text('{}')
            with self.assertRaisesRegex(ValueError, 'CAD export'):
                study.stage(path / 'run', mass)
            self.assertFalse((path / 'run').exists())


if __name__ == '__main__':
    unittest.main()
