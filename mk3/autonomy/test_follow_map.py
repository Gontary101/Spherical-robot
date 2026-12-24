"""Static obstacles may veto a guide identification, never a collision track."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from mission import Mission


def row(x, identifier=7, age=0.):
    return identifier, x, 0., 0., 0., .1, .2, .25, age


class FollowMap(unittest.TestCase):
    def setUp(self):
        # A quarter turn and a translation map x=2 to the middle of cell (2,1).
        occ = np.zeros((4, 3), bool)
        occ[2, 1] = occ[-1, 1] = True
        prior = dict(occ=occ, origin=(4., -1.), cell=.2)
        tracker = SimpleNamespace(tracks=[SimpleNamespace(id=i, z0=np.array([1.7, 0.])) for i in [7, 8]])
        self.nav = SimpleNamespace(prior=prior, pos=np.zeros(3), tracker=tracker, track=Mock(), stop=Mock(),
                                   p2m=(0., 1., 4.3, -2.5), sure=True)
        self.m = Mission(self.nav)
        self.m.follow(observations_only=True, fixed_map=True)
        self.m.task = dict(self.m.tasks.pop(), t0=0.)
        self.m._empty = lambda q: False
        self.m._fenced = lambda *a: False

    def step(self, t, *rows):
        self.m.t = t
        self.nav.people = list(rows)
        self.nav.track.reset_mock()
        self.nav.stop.reset_mock()
        self.m._follow({}, {})
        self.assertEqual(self.nav.people, list(rows))

    def test_acquisition(self):
        self.step(0., row(2.), row(1.7, 8, .1))
        self.assertIsNone(self.m.person)
        self.step(.1, row(2.), row(2.4, 8))
        self.assertEqual(self.m.person["id"], 8)

    def test_hold_id_and_original_deadline(self):
        self.step(0., row(1.7))
        self.step(2., row(2.), row(1.7, 8))
        self.nav.stop.assert_called_once()
        self.nav.track.assert_not_called()
        self.assertEqual(self.m.person["t"], 0.)
        self.assertEqual(self.m.person["id"], 7)
        self.assertEqual(len(self.m.person["trail"]), 1)
        self.step(self.m.GIVE_UP + .1, row(2.))
        self.assertEqual(self.m.results[-1]["result"], "failed")

    def test_replacement(self):
        self.step(0., row(1.7))
        self.step(.1, row(2., 8))
        self.assertEqual(self.m.person["t"], 0.)
        self.step(.2, row(1.7, 8))
        self.assertEqual(self.m.person["id"], 8)

    def test_unknown_cells_and_no_registration(self):
        self.assertTrue(self.m._fixed_obstacle(row(2.)))
        self.assertFalse(self.m._fixed_obstacle(row(1.45)))  # negative index
        self.assertFalse(self.m._fixed_obstacle(row(2.4)))
        self.nav.sure = "provisional"
        self.assertFalse(self.m._fixed_obstacle(row(2.)))
        self.nav.sure = True
        self.nav.p2m = None
        self.assertFalse(self.m._fixed_obstacle(row(2.)))
        self.nav.prior = None
        self.step(0., row(2.))
        self.assertEqual(self.m.person["id"], 7)

    def test_opt_in_and_validation(self):
        with self.assertRaises(ValueError):
            self.m.follow(fixed_map=True)
        self.m.follow(observations_only=True)
        self.m.task = dict(self.m.tasks.pop(), t0=0.)
        self.step(0., row(2.))
        self.assertEqual(self.m.person["id"], 7)
