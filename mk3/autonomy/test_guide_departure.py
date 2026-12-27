"""One initial guide choice, with independent free-space evidence."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from follow_confirmation import ConfirmedFollow, clear_departure


def row(identifier, y=0., age=0., speed=.7):
    return identifier, 2.5, y, speed, 0., .05, .1, .25, age


def track(identifier, y=0.):
    return SimpleNamespace(id=identifier, hits=15, left=True, z0=np.array([1.5, y]),
                           trail=[[.1*i, 1.5 + .1*i, y, i < 4] for i in range(11)])


class Departure(unittest.TestCase):
    def setUp(self):
        self.k, self.other = track(7), track(8, 1.)
        self.occ = np.zeros((80, 80), bool)
        prior = dict(occ=self.occ, cell=.1, origin=(-4., -4.))
        self.n = SimpleNamespace(people=[], tracker=SimpleNamespace(tracks=[self.k, self.other]),
                                 prior=prior, p2m=(1., 0., 0., 0.), pos=np.zeros(3),
                                 sure=True, deaf=False, low=False, guide_departure=True,
                                 track=Mock(), stop=Mock(), goal=None)
        self.m = ConfirmedFollow(self.n)
        self.m.follow()
        self.m.task = dict(self.m.tasks.pop(), t0=0.)
        self.m._fenced = lambda *args: False
        self.m._empty = lambda q: False

    def scan(self, t, *rows):
        self.n.people = list(rows)
        self.m.t = t
        self.m._follow({}, {})
        self.assertEqual(self.n.people, list(rows))

    def test_departure_with_nearby_false_track(self):
        self.other.left = False
        self.scan(1., row(8), row(7))
        self.assertEqual(self.m.person["id"], 7)
        self.n.track.assert_called_once()

    def test_repeated_returns_do_not_confirm_a_facade(self):
        self.k.left, self.k.hits = False, 120
        self.scan(1., row(7))
        self.scan(3., row(7))
        self.scan(25.1, row(7))
        self.assertIsNone(self.m.person)
        self.n.track.assert_not_called()
        self.assertEqual(self.m.results[-1]["result"], "failed")

    def test_inconsistent_centroid(self):
        self.scan(1., row(7, speed=-.9))
        self.k.trail.insert(6, [.55, .4, 0., True])
        self.scan(2., row(7))
        self.assertIsNone(self.m.person)

    def test_ambiguity_and_coasting(self):
        self.scan(1., row(7), row(8, 1.))
        self.scan(1.1, row(7), row(8, 1., .1))
        self.scan(1.2, row(8, 1., .2))
        self.assertIsNone(self.m.person)
        self.n.track.assert_not_called()
        self.scan(2.5, row(7))
        self.assertEqual(self.m.person["id"], 7)

    def test_loss_of_map_cannot_restart_a_continuous_order(self):
        self.scan(1., row(7))
        self.m.person = None
        self.scan(5., row(8, 1.))
        self.assertIsNone(self.m.person)

    def test_map_registration_and_extent(self):
        self.n.sure = False
        self.scan(1., row(7))
        self.n.sure = True
        self.n.p2m = (1., 0., 1.5, 0.)
        self.scan(2., row(7))
        self.assertIsNone(self.m.person)
        self.n.p2m = (0., 1., .25, .25)
        self.occ[52, 42] = True
        self.scan(3., row(7))
        self.assertIsNone(self.m.person)
        self.occ[52, 42] = False
        self.scan(4., row(7))
        self.assertEqual(self.m.person["id"], 7)

    def test_both_rays_must_be_clear(self):
        self.occ[44, 60] = True
        self.assertTrue(clear_departure(self.n, self.k.z0, (2.5, 0.)))
        self.assertFalse(clear_departure(self.n, self.other.z0, (2.5, 0.)))
        self.n.prior["seen"] = np.ones_like(self.occ)
        self.n.prior["seen"][40, 45] = False
        self.assertFalse(clear_departure(self.n, self.k.z0, (2.5, 0.)))

    def test_default_preserves_normal_acquisition(self):
        self.n.guide_departure = False
        self.k.left = False
        self.scan(1., row(7))
        self.assertEqual(self.m.person["id"], 7)
