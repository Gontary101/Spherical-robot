"""Station geometry, independent of any scene assets."""
from types import SimpleNamespace
import unittest

import numpy as np

from follow_visibility import VisibleFollow, choose, visible
from mission import KEEP


class ViewTest(unittest.TestCase):
    def setUp(self):
        occ = np.zeros((120, 100), bool)
        occ[35:42, 48:53] = True
        self.nav = SimpleNamespace(prior=dict(occ=occ, origin=(0., 0.), cell=.1),
                                   sure=True, p2m=(1., 0., 0., 0.), pos=np.array([5.2, 1.5, 0.]))
        self.q = dict(x=np.array([5., 5.5]))
        self.g = np.array([5., 5.5 - KEEP])

    def test_deflection(self):
        g = choose(self.nav, self.q, self.g)
        self.assertAlmostEqual(np.linalg.norm(g - self.q["x"]), KEEP)
        self.assertGreater(abs(g[0] - 5.), .5)
        self.assertTrue(visible(g, self.q["x"], np.array([[5.25, 4.15], [4.85, 4.15]]), .3))

    def test_registration(self):
        self.nav.p2m = (0., -1., 0., 10.)
        self.nav.pos = np.array([8.5, 5.2, 0.])
        self.q["x"] = np.array([4.5, 5.])
        g = choose(self.nav, self.q, np.array([4.5 + KEEP, 5.]))
        self.assertGreater(abs(g[1] - 5.), .5)
        self.assertAlmostEqual(np.linalg.norm(g - self.q["x"]), KEEP)

    def test_no_permission(self):
        self.nav.sure = "provisional"
        self.assertIsNone(choose(self.nav, self.q, self.g))
        self.nav.sure = True
        self.nav.p2m = None
        self.assertIsNone(choose(self.nav, self.q, self.g))

    def test_no_available_choice(self):
        self.nav.prior["occ"][:] = True
        self.assertIsNone(choose(self.nav, self.q, self.g))
        self.nav.prior["occ"][:] = False
        self.assertIsNone(choose(self.nav, self.q, self.g))


class FollowStation(unittest.TestCase):
    def setUp(self):
        occ = np.zeros((120, 100), bool)
        occ[35:42, 48:53] = True
        n = self.n = SimpleNamespace(prior=dict(occ=occ, origin=(0., 0.), cell=.1),
                                     sure=True, p2m=(1., 0., 0., 0.), pos=np.array([5.2, 1.5, 0.]),
                                     deaf=[], start=None, yaw=0., tracker=SimpleNamespace(tracks=[]))
        n.stop = lambda: setattr(n, "goal", None)

        def track(x):
            if n.goal is None:
                n.goal = dict(xy=x)
            n.goal.update(xy=x)

        n.track = track
        n.stop()
        m = self.m = VisibleFollow(n)
        m.follow()
        m.task = dict(m.tasks.pop(), t0=0.)
        m._empty = lambda q: False
        m._fenced = lambda a, b: False
        x = np.array([5., 5.5])
        m.person = dict(id=7, x=x, v=np.zeros(2), t=0., others=set(), was=[(0., x)], trail=[np.array([5., 2.]), x])
        n.people = [(7, 5., 5.5, 0., 0., .1, .2, .25, 0.)]

    def step(self, t):
        self.m.t = t
        self.m._follow({}, {})

    def test_wait_and_limit(self):
        self.step(.9)
        self.assertNotIn("align", self.n.goal)
        self.step(1.)
        self.assertTrue(self.n.goal["align"])
        np.testing.assert_array_equal(self.n.goal["xy"], self.n.pos[:2])
        self.step(4.)
        self.assertNotIn("align", self.n.goal)

    def test_loss(self):
        self.step(1.)
        self.n.people.clear()
        self.step(2.3)
        self.assertIsNone(self.n.goal)
        self.assertEqual(self.m.person["t"], 1.)
        self.assertEqual(self.m.state, "searching")

    def test_continuous_trail(self):
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.step(1.)
        self.assertNotIn("align", self.n.goal)

    def test_doubt(self):
        self.n.sure = "provisional"
        self.step(1.)
        self.assertNotIn("align", self.n.goal)

    def test_expired_station(self):
        self.step(.9)
        self.assertIn("station", self.m.person)
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.step(1.)
        self.assertNotIn("align", self.n.goal)

    def test_withdrawn_map(self):
        self.step(.9)
        self.assertIn("station", self.m.person)
        self.n.prior = None
        self.step(1.)
        self.assertNotIn("align", self.n.goal)

    def test_map_boundary(self):
        self.m.person["x"] = np.array([-.1, 5.5])
        self.assertIsNone(choose(self.n, self.m.person, np.array([0., 4.])))

    def test_oncoming_with_a_live_target(self):
        self.n.low, self.n.view, self.n.SLOW = False, object(), .25
        self.n.protect_sightline = True
        self.m.person["trail"] = self.m.person["trail"][-1:]
        walker = (8, 5.2, 5.8, 0., -1., .05, .2, .25, 0.)
        self.n.people.append(walker)
        self.step(.5)
        np.testing.assert_array_equal(self.n.goal["xy"], self.n.pos[:2])
        self.assertEqual(self.m.person["yield_for"], (8, 4.5))
        self.assertEqual(self.n.people[-1], walker)
        self.step(4.6)
        self.assertGreater(np.linalg.norm(self.n.goal["xy"] - self.n.pos[:2]), .9)

    def test_progress_during_a_deliberate_pause_between_walkers(self):
        self.n.low, self.n.view, self.n.SLOW = False, object(), .25
        self.n.protect_sightline = self.n.yield_progress = True
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.n.trail = ["slow approach"]
        self.n.people.append((8, 5.2, 5.8, 0., -1., .05, .2, .25, 0.))
        self.step(.5)
        for x, y, speed, age in [(5.2, -.5, .4, 0.), (5.2, .2, .4, .1),
                                 (5.2, .2, -.8, 0.), (6.2, .2, .4, 0.)]:
            self.n.people.append((9, x, y, 0., speed, .05, .2, .25, age))
            self.step(.6)
            self.n.people.pop()
            self.assertEqual(self.n.trail, ["slow approach"])
        self.n.people.append((9, 5.2, .2, 0., .4, .05, .2, .25, 0.))
        self.step(.7)
        self.assertEqual(self.n.trail, [])
        self.assertEqual(self.m.person["yield_for"], (8, 4.5))
        self.assertEqual(self.m.person["id"], 7)
        self.assertEqual(len(self.m.person["trail"]), 1)
        self.n.trail = ["moving again"]
        self.step(4.6)
        self.assertEqual(self.n.trail, ["moving again"])

    def test_measured_front_crossing(self):
        self.n.low, self.n.view, self.n.SLOW = False, object(), .25
        self.n.protect_sightline = self.n.yield_progress = True
        self.n.yield_front = dict(resets_s=[])
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.n.trail = ["slow approach"]
        self.n.people.append((8, 5.2, 5.8, 0., -1., .05, .2, .25, 0.))
        self.step(.5)
        self.assertEqual(self.m.person["yield_for"], (8, 4.5))
        self.n.people[-1] = (8, 5.2, 2.8, 0., 0., .05, .2, .25, 0.)
        self.step(4.4)
        self.assertEqual(self.n.trail, ["slow approach"])
        for who, x, y, speed, age in [(9, 5.2, 2.8, 0., 0.), (8, 5.2, 2.8, 0., .1),
                                       (8, 5.2, 3., 0., 0.), (8, 6.3, 2., 0., 0.),
                                       (8, 5.2, 2.8, .4, 0.)]:
            self.n.people[-1] = (who, x, y, 0., speed, .05, .2, .25, age)
            self.step(4.5)
            self.assertEqual(self.n.trail, ["slow approach"])
        self.n.people[-1] = (8, 5.2, 2.8, 0., 0., .05, .2, .25, 0.)
        self.step(4.5)
        self.assertEqual(self.n.trail, [])
        self.assertEqual(self.n.yield_front["resets_s"], [4.5])
        self.assertEqual(self.m.person["yield_for"], (8, 4.5))
        self.assertEqual(self.m.person["id"], 7)
        self.assertEqual(len(self.m.person["trail"]), 1)
        self.n.trail = ["moving again"]
        self.step(4.6)
        self.assertEqual(self.n.trail, ["moving again"])
        self.assertEqual(self.n.yield_front["resets_s"], [4.5])

    def test_front_pause_requires_a_live_guide(self):
        self.n.low, self.n.view, self.n.SLOW = False, object(), .25
        self.n.protect_sightline = self.n.yield_progress = True
        self.n.yield_front = dict(resets_s=[])
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.n.trail = ["slow approach"]
        self.n.people.append((8, 5.2, 5.8, 0., -1., .05, .2, .25, 0.))
        self.step(.5)
        self.n.people = [(8, 5.2, 2.8, 0., 0., .05, .2, .25, 0.)]
        self.step(.6)
        self.assertEqual(self.n.trail, ["slow approach"])
        self.assertEqual(self.n.yield_front["resets_s"], [])
        self.step(1.8)
        self.assertEqual(self.m.person["t"], .5)
        self.assertEqual(self.m.state, "searching")
        self.assertIsNone(self.n.goal)

    def test_wait_is_not_a_measurement(self):
        self.n.low, self.n.view, self.n.SLOW = False, object(), .25
        self.n.protect_sightline = True
        self.m.person["trail"] = self.m.person["trail"][-1:]
        self.n.people.append((8, 5.2, 5.8, 0., -1., .05, .2, .25, 0.))
        self.step(.5)
        self.n.people.clear()
        self.step(1.8)
        self.assertEqual(self.m.person["t"], .5)
        self.assertEqual(self.m.state, "searching")
        self.assertIsNone(self.n.goal)
