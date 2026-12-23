"""Observations and coasted tracks serve different purposes."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from mission import Mission


def row(age, identifier=7, x=2., speed=0.):
    return identifier, x, 0., speed, 0., .1, .2, .25, age


class FollowAge(unittest.TestCase):
    def setUp(self):
        tracker = SimpleNamespace(tracks=[SimpleNamespace(id=i, z0=np.array([2., 0.])) for i in [7, 8]])
        self.nav = SimpleNamespace(prior=None, pos=np.zeros(3), tracker=tracker, track=Mock(), stop=Mock())
        self.m = Mission(self.nav)
        self.m.follow(observations_only=True)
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

    def test_default_preserves_reference_behaviour(self):
        self.m.follow()
        self.m.task = dict(self.m.tasks.pop(), t0=0.)
        self.step(0., row(0.))
        self.step(2., row(2.))
        self.assertEqual(self.m.person["t"], 2.)
        self.nav.track.assert_called_once()

    def test_wait_and_reacquire(self):
        self.step(0., row(.1))
        self.assertIsNone(self.m.person)
        self.step(.1, row(0.))
        self.step(4.1, row(4., x=3.), row(0., 8))
        self.assertEqual(self.m.person["id"], 7)
        self.assertEqual(self.m.person["t"], .1)
        self.assertEqual(len(self.m.person["trail"]), 1)
        self.nav.stop.assert_called_once()
        self.nav.track.assert_not_called()
        self.step(4.2, row(0.))
        self.assertEqual(self.m.person["t"], 4.2)
        self.nav.track.assert_called_once()

    def test_predicted_replacement_and_timeout(self):
        self.step(0., row(0.))
        self.step(3., row(.4, 8))
        self.assertEqual(self.m.person["id"], 7)
        self.step(self.m.GIVE_UP + .1)
        self.assertEqual(self.m.results[-1]["result"], "failed")
        self.nav.stop.assert_called_once()

    def test_moving_guide_search_uses_last_measurement(self):
        self.step(0., row(0., speed=1.))
        self.step(1.3, row(1.3, x=3.3, speed=1.))
        self.assertEqual(self.m.state, "searching")
        np.testing.assert_allclose(self.nav.track.call_args[0][0], [3.5, 0.])
