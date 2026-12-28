"""One-scan voting, grazing incidence and strict inequalities in loop closure."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
import loops
import slam


class Plane:
    """An ideal vertical patch centred at the origin."""
    def normals(self):
        return np.array([[1., 0., 0., 0.]])

    def points(self):
        return np.zeros((1, 4))

    def batch_nearest_neighbor_search(self, scan):
        return np.zeros(len(scan), dtype=int), (scan ** 2).sum(axis=1)


class Votes(unittest.TestCase):
    def orient(self, origins, samples=None):
        p = Plane()
        if samples is None:
            samples = [np.zeros((1, 3)) for _ in origins]
        eyes = [np.array([a, 0., .376]) for a in origins]
        return int(loops.observed_side(p, p, samples, eyes)[0])

    def test_vote_is_per_scan(self):
        self.assertEqual(self.orient([2., -2.], [np.zeros((300, 3)), np.zeros((1, 3))]), 0)

    def test_abstain_inside_two_voxels(self):
        d = 2 * loops.VOXEL
        for sign in (-1, 1):
            self.assertEqual(self.orient([sign * d]), 0)
            self.assertEqual(self.orient([sign * np.nextafter(d, np.inf)]), sign)

    def test_decisive_consensus(self):
        self.assertEqual(self.orient([1., 1., 1., 0.]), 1)
        self.assertEqual(self.orient([1., 1., 1., -1.]), 0)
        self.assertEqual(self.orient([-1.] * 7 + [1.]), -1)
        self.assertEqual(self.orient([-1.] * 6 + [1.]), 0)

    def test_empty_and_distant_scans_do_not_vote(self):
        self.assertEqual(self.orient([1., -1., -1.],
                                     [np.zeros((1, 3)), np.empty((0, 3)), np.ones((1, 3))]), 1)

    def test_threshold_uses_the_original_denominator(self):
        q = SimpleNamespace(B=np.eye(4), key=1, at=10., seen=(9., 11.))
        t = SimpleNamespace(B=np.eye(4), key=0, at=0.)
        m = (np.eye(4), None, .95, .9, 170, 0)
        i = np.arange(100)
        for n in (19, 20, 21):
            with patch.object(loops, 'checked_hits', return_value=(i, i, i < 90, i < n)):
                lp = slam.loop(q, t, m, .3)
                self.assertEqual(lp['opposed'], n)
                self.assertEqual(lp['face_share'], (90 - n) / 100)
                self.assertEqual(lp['share'], .9)
                self.assertEqual(lp['ok'], n == 19)


if __name__ == '__main__':
    unittest.main()
