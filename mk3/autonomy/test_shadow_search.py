"""Stationary lidar support may only finish an already observed pair."""
from types import SimpleNamespace
import unittest

import numpy as np
from cluster_gates import stopped_in_shadow, vertical_patch
from follow_confirmation import ConfirmedFollow


class Occlusion(unittest.TestCase):
    def setUp(self):
        self.target = SimpleNamespace(x=np.array([3., 0., .3, 0.]), far=1., person=True,
                                      seen=7., still=.9, r=.25)
        self.other = SimpleNamespace(x=np.array([1.5, 0., 0., -.6]), person=True, seen=8.1, r=.25)

    def estimate(self):
        return stopped_in_shadow(self.target, [self.target, self.other], np.zeros(3), 8.2, 1.2)

    def test_scoped_prediction(self):
        original = self.target.x.copy()
        np.testing.assert_allclose(self.estimate(), [3. - .3 * .85, 0.])
        np.testing.assert_array_equal(self.target.x, original)
        self.assertEqual(self.target.seen, 7.)

    def test_no_block(self):
        for x, y in ((4., 0.), (1., .3), (2.4, 0.), (-1., 0.)):
            self.other.x[:2] = [x, y]
            self.assertIsNone(self.estimate())

    def test_no_coasting_occluder(self):
        self.other.seen = 8.
        self.assertIsNone(self.estimate())

    def test_short_or_late_or_mobile(self):
        for attr, value in (("person", False), ("far", .3), ("seen", 6.9), ("seen", 8.),
                            ("still", .6), ("still", 1.1)):
            before = getattr(self.target, attr)
            setattr(self.target, attr, value)
            self.assertIsNone(self.estimate())
            setattr(self.target, attr, before)
        self.target.x[2] = .45
        self.assertIsNone(self.estimate())

    def test_patch(self):
        p = np.column_stack((np.zeros(6), np.linspace(-.15, .16, 6), np.linspace(.4, 1., 6)))
        self.assertTrue(vertical_patch(p, .25))
        self.assertFalse(vertical_patch(p[:-1], .25))
        self.assertFalse(vertical_patch(p * [1., 1., .5], .25))
        self.assertFalse(vertical_patch(p * [1., 2., 1.], .25))


class Pair(unittest.TestCase):
    def trial(self, first=11.2, second=11.3, old=.3, new=.2, speed=.2,
              rival=False, enabled=True, shadow=True, coast=False):
        track = SimpleNamespace(id=5, z0=np.asarray([-1., 0.]), seen=first)
        if shadow:
            track.shadow_seen = first
        nav = SimpleNamespace(shadow_search=enabled, tracker=SimpleNamespace(tracks=[track]), prior=None)
        follow = ConfirmedFollow(nav)
        follow.task = dict(observations_only=True, fixed_map=True)
        q = dict(id=5, t=10., x=np.zeros(2), v=np.array([speed, 0.]), others=set())
        follow.t = first
        nav.people = [(5, old, 0., .2, 0., .04, .15, .24, .0)]
        self.assertFalse(follow._match(q, nav.people, True))
        self.assertEqual(q["t"], 10.)
        follow.t = second
        track.seen = second
        nav.people = [(5, new, 0., .2, 0., .04, .15, .24, .1 if coast else .0)]
        if rival:
            nav.people.append((6, 1., 0., .2, 0., .04, .15, .24, .0))
        result = follow._match(q, [r for r in nav.people if not r[8]], True)
        self.assertEqual(q["t"], 10.)
        return result

    def test_pair(self):
        self.assertTrue(self.trial())

    def test_hard_deadline(self):
        self.assertFalse(self.trial(first=11.3, second=11.4))
        self.assertFalse(self.trial(second=11.4))
        self.assertFalse(self.trial(first=11.201, second=11.301))

    def test_no_unique_stationary_measurement(self):
        for k, v in (("old", .4), ("new", .4), ("new", -.3), ("speed", .25),
                     ("rival", True), ("enabled", False), ("shadow", False), ("coast", True)):
            with self.subTest(field=k):
                self.assertFalse(self.trial(**{k: v}))
