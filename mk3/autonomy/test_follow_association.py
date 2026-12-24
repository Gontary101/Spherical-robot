"""Association tests using synthetic observations only."""
from types import SimpleNamespace
import unittest

import numpy as np

from follow_association import RegisteredFollow, candidate


class DelayTest(unittest.TestCase):
    def setUp(self):
        self.q = dict(x=np.zeros(2), v=np.array([0., .8]), t=10., others={40})
        self.k = SimpleNamespace(id=12, t0=13., z0=np.array([.1, 2.4]), hits=8)
        tracker = SimpleNamespace(tracks=[self.k])
        self.m = RegisteredFollow(SimpleNamespace(tracker=tracker, prior=None))
        self.m.t = 13.7
        self.row = (12, .11, 3., 0., .8, .03, .15, .24, 0.)

    def again(self, rows):
        self.m.nav.people = rows
        return self.m._again(self.q, rows)

    def test_confirmed_late(self):
        self.assertEqual(self.again([self.row]), [self.row])

    def test_never_predict(self):
        self.assertFalse(self.again([(*self.row[:-1], .1)]))

    def test_competing_tracks(self):
        self.assertFalse(self.again([self.row, (13, *self.row[1:])]))
        self.q["others"].add(12)
        self.assertFalse(self.again([self.row]))

    def test_timing(self):
        for start in (12., 13.1):
            self.k.t0 = start
            self.assertFalse(self.again([self.row]))

    def test_wrong_direction(self):
        for x, y in ((.1, 1.8), (.7, 2.4), (.1, 2.6), (.1, 5.)):
            self.assertFalse(candidate(self.q, self.k, (12, x, y, *self.row[3:]), self.m.t))

    def test_wrong_appearance(self):
        self.k.z0 = np.array([-.8, 2.4])
        self.assertFalse(self.again([self.row]))
        self.k.z0 = np.array([.1, 2.4])
        self.k.hits = 4
        self.assertFalse(self.again([self.row]))

    def test_foreign_birth_and_occluded_alternative(self):
        rival = SimpleNamespace(id=13, t0=10.4, z0=np.array([4., 1.]), hits=10)
        self.m.nav.tracker.tracks.append(rival)
        rows = [self.row, (13, *self.row[1:])]
        self.assertEqual(self.again(rows), [self.row])
        rival.z0 = np.array([0., .3])
        self.assertFalse(self.again(rows))
        self.m.nav.people = [self.row, (13, *self.row[1:-1], .1)]
        self.assertFalse(self.m._again(self.q, [self.row]))


class Rejection(unittest.TestCase):
    def setUp(self):
        self.q = dict(id=5, x=np.zeros(2), v=np.array([0., .8]), t=10., others={40})
        self.k = SimpleNamespace(id=12, t0=13., z0=np.array([.1, 2.4]), hits=8)
        tracker = SimpleNamespace(tracks=[self.k])
        occ = np.zeros((50, 20), bool)
        occ[10:20, 4:7] = True
        prior = dict(occ=occ, origin=(0., 0.), cell=.1)
        self.m = RegisteredFollow(SimpleNamespace(tracker=tracker, prior=prior, p2m=(1., 0., 0., 0.), sure=True))
        self.m.task = dict(observations_only=True, fixed_map=True)
        self.m.t = 13.7
        self.row = (12, .11, 3., 0., .8, .03, .15, .24, 0.)
        self.hit = (5, .5, 1.5, 0., .8, .03, .15, .24, 0.)
        self.edge = (5, .39, 1.5, 0., .8, .03, .15, .24, 0.)

    def match(self, *rows):
        self.m.nav.people = list(rows)
        return self.m._match(self.q, [r for r in rows if not self.m._fixed_obstacle(r) and r[8]==0], True)

    def test_two_hits(self):
        self.assertFalse(self.match(self.hit))
        self.assertFalse(self.match(self.hit))
        self.assertFalse(self.match(self.edge))
        self.assertEqual(self.match(self.edge, self.row), [self.row])
        self.assertEqual(self.m.nav.people, [self.edge, self.row])
        self.assertIn(5, self.q["others"])

    def test_coasting_is_not_evidence(self):
        self.assertFalse(self.match(self.hit))
        self.assertFalse(self.match((*self.hit[:-1], .1)))
        self.assertEqual(self.match(self.edge), [self.edge])
        self.assertNotIn(5, self.q["others"])

    def test_no_reassignment_without_motion(self):
        self.assertFalse(self.match(self.hit))
        self.assertFalse(self.match(self.hit))
        self.assertFalse(self.match((12, .11, 2.4, *self.row[3:])))
