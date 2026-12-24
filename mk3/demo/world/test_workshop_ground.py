"""Checks of the workshop floor coverage proof, independent of Blender."""
import unittest
import numpy as np
from check_holes import floor_rectangle


class Ground(unittest.TestCase):
    def setUp(self):
        self.corners = np.array([[55., -5., 0.], [64.6, -5., 0.],
                                 [64.6, 5., 0.], [55., 5., 0.]])
        self.bounds = (55., 64.6, -5., 5.)

    def test_complete(self):
        for faces in ([[0, 1, 2], [2, 3, 0]], [[0, 1, 3], [3, 1, 2]]):
            self.assertTrue(floor_rectangle(self.corners[faces].astype(np.float32), *self.bounds))

    def test_missing_and_overlapping(self):
        for faces in ([[0, 1, 2]], [[0, 1, 2], [0, 1, 2]], [[0, 1, 2], [0, 1, 3]],
                      [[0, 1, 2], [2, 3, 3]], [[0, 1, 2], [0, 3, 2]]):
            self.assertFalse(floor_rectangle(self.corners[faces], *self.bounds))

    def test_cracked_or_nonfinite(self):
        for axis in (0, 1, 2):
            for amount in (2e-5, .01, np.inf, np.nan):
                f = self.corners[[[0, 1, 2], [0, 2, 3]]]
                f[0, 0, axis] += amount
                self.assertFalse(floor_rectangle(f, *self.bounds))


if __name__ == "__main__":
    unittest.main()
