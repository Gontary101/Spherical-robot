"""Waypoint changes must preserve a live observation history when requested."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from mission import Mission
from play import Play


def fixture(continuous):
    p = Play.__new__(Play)
    p.i, p.help, p.done, p.verbose, p.cargo = -1, 0, [], False, {}
    p.m = dict(kind="follow")
    p.steps = [dict(do="follow", place=site) for site in ("one", "two")]
    p.places = {"one": [1., 0., 0.], "two": [2., 0., 0.]}
    p.nav = SimpleNamespace(state="drive", prior=None, stop=Mock())
    p.sim = SimpleNamespace(plane_xy=lambda: np.zeros(2), t=0., path_len=0.)
    p.stage = SimpleNamespace(actors=SimpleNamespace(find=lambda name: dict(p=np.array([1., 0.]))), log=[])
    p.mis = Mission(p.nav)
    p._guide = Mock(return_value=None)
    if continuous:
        p.enable_continuous_follow()
    p._begin()
    p.mis.task = p.mis.tasks.pop()
    p.mis.t = 0.
    p.mis._start()
    p.mis.person = dict(id=19, t=1., others={7, 42})
    p.mis.t = p.sim.t = 1.5
    return p


class Continuous(unittest.TestCase):
    def test_keep_only_across_waypoints(self):
        p = fixture(True)
        task, q = p.mis.task, p.mis.person
        p._advance()
        self.assertTrue(p.done[0]["ok"])
        self.assertEqual(p.i, 1)
        self.assertEqual(p._guide.call_count, 2)
        self.assertIs(p.mis.task, task)
        self.assertIs(p.mis.person, q)
        self.assertEqual(q["t"], 1.)
        self.assertFalse(p.mis.tasks)
        p.nav.stop.assert_not_called()
        p.stage.actors.find = lambda name: dict(p=np.array([2., 0.]))
        p._advance()
        self.assertTrue(p.done[1]["ok"])
        self.assertIsNone(p.mis.task)
        p.nav.stop.assert_called_once()

    def test_default_cancels(self):
        p = fixture(False)
        p._advance()
        self.assertIsNone(p.mis.task)
        self.assertEqual(len(p.mis.tasks), 1)
        p.nav.stop.assert_called_once()

    def test_lost_guide_does_not_authorize_another_selection(self):
        for continuous in (False, True):
            p = fixture(continuous)
            p.stage.actors.find = lambda name: dict(p=np.array([5., 0.]))
            p.mis._finish("failed", "lost the person")
            p._advance()
            self.assertEqual(p.help, 1)
            self.assertEqual([e["ok"] for e in p.done], [False])
            if continuous:
                self.assertEqual(p.i, len(p.steps))
                self.assertEqual(p.stage.log[-1]["unattempted"], 1)
                self.assertEqual(p._guide.call_count, 1)
                self.assertFalse(p.mis.tasks)
                p.nav.stop.assert_called_once()
            else:
                self.assertEqual(p.i, 1)
                self.assertEqual(p._guide.call_count, 2)
                self.assertEqual(len(p.mis.tasks), 1)

    def test_next_way_blocked(self):
        p = fixture(True)
        p._guide.return_value = "no way"
        p._advance()
        self.assertEqual([e["ok"] for e in p.done], [True, False])
        self.assertEqual(p.help, 1)
        self.assertIsNone(p.mis.task)
        p.nav.stop.assert_called_once()

    def test_fresh_mission_only(self):
        p = fixture(False)
        with self.assertRaises(ValueError):
            p.enable_continuous_follow()
        p.i = -1
        p.m["kind"] = "trip"
        with self.assertRaises(ValueError):
            p.enable_continuous_follow()

    def test_select_policy_before_start(self):
        for name in ("measured", "registered", "visible", "confirmed"):
            p = fixture(False)
            p.i = -1
            p.mis = Mission(p.nav, home=(1., 2.))
            p.enable_follow_policy(name)
            self.assertEqual(p.mis.home, (1., 2.))
            self.assertIs(p.mis.nav, p.nav)
            self.assertEqual(p.stage.log[-1]["policy"], name)
            p._begin()
            self.assertTrue(p.mis.tasks[0]["observations_only"])
            self.assertEqual(p.mis.tasks[0].get("fixed_map", False), name != "measured")
            with self.assertRaises(ValueError):
                p.enable_follow_policy(name)

    def test_invalid_or_pending_policy(self):
        p = fixture(False)
        with self.assertRaises(ValueError):
            p.enable_follow_policy("unknown")
        p.i = -1
        with self.assertRaises(ValueError):
            p.enable_follow_policy("visible")
