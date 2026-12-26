"""The optional pedestrian rule can only react to the live simulator."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import play


class Pedestrians(unittest.TestCase):
    def make(self):
        people = play.Actors([play.person("walker", [(0., -2.), (0., 2.)], loop=False)], key="demo")
        people.body = (0., True)
        people.phones = []
        people.ball_off = .45
        people.ball_event = dict(holds=0, steers=0)
        return people

    def journey(self, visible):
        actors = self.make()
        if visible:
            actors.ground_ball = np.zeros(2)
        out = []
        for tick in range(230):
            out.append(actors.step(.02, np.array([3., 3.]))[0, :2])
        return np.array(out), actors.ball_event

    def test_disc(self):
        paths, stats = self.journey(True)
        self.assertGreaterEqual(np.linalg.norm(paths, axis=1).min(), .45 - .000001)
        self.assertLessEqual(np.linalg.norm(np.diff(paths, axis=0), axis=1).max(), .0220001)
        self.assertGreater(stats["steers"], 0)
        self.assertEqual(stats["holds"], 0)
        self.assertGreater(paths[-1, 1], 1.9)
        plain, stats = self.journey(False)
        self.assertLess(np.linalg.norm(plain, axis=1).min(), .02)
        self.assertEqual(stats["steers"], 0)

    def test_no_block_leaving_ball(self):
        people = self.make()
        people.ground_ball = np.array([0., .4])
        self.assertFalse(people._ball_obstructs([0., 0.], [0., -.02]))
        self.assertTrue(people._ball_obstructs([0., 0.], [0., .02]))

    def test_no_tangent_chatter(self):
        people = self.make()
        walker = people.dyn[0]
        walker["p"] = np.array([-.65, 0.])
        people.ground_ball = np.zeros(2)
        robot = np.array([3., 3.])
        left = people._past_ball(walker, np.array([.99, .1]), robot, 1.)
        self.assertGreater(left[1], 0.)
        right = people._past_ball(walker, np.array([.99, -.1]), robot, 1.)
        np.testing.assert_array_equal(right, np.zeros(2))
        self.assertEqual(walker["wait"], .30)
        people.ground_ball = None
        people._past_ball(walker, left, robot, 1.)
        self.assertNotIn("ball_side", walker)

    def test_elevation(self):
        people = self.make()
        people.ball_geom = 0
        sim = play.PlaySim.__new__(play.PlaySim)
        pos = np.array([[5., 6., .23]])
        sim.w = SimpleNamespace(peds=people, to_plane=lambda p: p, ground=lambda x,y: .12)
        sim.r = SimpleNamespace(d=SimpleNamespace(geom_xpos=pos))
        with patch.object(play.Sim, "_peds"):
            sim._peds(.02)
            pos[0] = [8., 7., 1.]
            np.testing.assert_array_equal(people.ground_ball, [5., 6.])
            sim._peds(.02)
            self.assertIsNone(people.ground_ball)
