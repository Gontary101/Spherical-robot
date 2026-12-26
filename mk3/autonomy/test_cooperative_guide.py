"""Actor rules are confined to the explicitly cooperative scenario."""

from types import SimpleNamespace
import unittest

import numpy as np
from play import Actors, Play, person


class CooperativeGuide(unittest.TestCase):
    def act(self, start, end, cooperative=True, clear=True, corner=False):
        guide = person("guide", [[start, 0.0], [end, 0.0]], 0.9, 0.0, False)
        actors = Actors([guide])
        plan = actors.guide_plan = SimpleNamespace(
            segment=lambda a, b: clear,
            allow=lambda a, b: True,
            cooperative=cooperative,
            pauses=0,
            pause_seconds=0.0,
            paced_seconds=0.0,
        )
        if corner:
            p = Play.__new__(Play)
            p.i, p.cooperative_guide = -1, cooperative
            p.stage = SimpleNamespace(actors=actors, log=[])
            p.enable_guide_wait()
            self.assertEqual(p.stage.log[0]["range_m"], 2.1)
        actors.step(0.02, np.zeros(2))
        return actors.find("guide"), plan

    def test_baseline(self):
        o, p = self.act(3.4, 5.0, False, False)
        self.assertAlmostEqual(o["v"][0], 0.9)
        self.assertEqual(p.pauses, 0)
        self.assertEqual(p.paced_seconds, 0.0)

    def test_only_when_leaving(self):
        o, p = self.act(3.4, 5.0)
        self.assertAlmostEqual(o["v"][0], 0.0)
        self.assertEqual(p.paced_seconds, 0.02)
        o, p = self.act(3.4, 1.0)
        self.assertAlmostEqual(o["v"][0], -0.9)
        self.assertEqual(p.paced_seconds, 0.0)

    def test_pace(self):
        o, p = self.act(3.0, 5.0)
        self.assertAlmostEqual(o["v"][0], 0.40)
        self.assertEqual(p.paced_seconds, 0.02)

    def test_wait(self):
        o, p = self.act(2.8, 5.0, clear=False)
        self.assertAlmostEqual(o["v"][0], 0.0)
        self.assertEqual(p.pause_seconds, 0.02)
        self.assertEqual(p.pauses, 1)

    def test_blind_corner(self):
        self.assertGreater(self.act(2.4, 5., clear=False)[0]["v"][0], 0.)
        self.assertEqual(self.act(2.4, 5., clear=False, corner=True)[0]["v"][0], 0.)
        self.assertGreater(self.act(2.4, 5., clear=True, corner=True)[0]["v"][0], 0.)
        self.assertGreater(self.act(2., 5., clear=False, corner=True)[0]["v"][0], 0.)

    def test_blind_corner_stationary_robot(self):
        actors = Actors([person("guide", [[2.11, 0.], [4., 0.]], .9, 0., False)])
        p = actors.guide_plan = SimpleNamespace(
            cooperative=True, corner_range=2.1, segment=lambda a, b: False,
            allow=lambda a, b: True, pauses=0, pause_seconds=0., paced_seconds=0.,
            wait_event=dict(restarts=0))
        for _ in range(90):
            actors.step(.02, np.zeros(2))
        robot = np.array([-.11, 0.])
        for _ in range(90):
            actors.step(.02, robot)
        self.assertEqual(p.pauses, 180)
        self.assertEqual(actors.find("guide")["p"][0], 2.11)
        for _ in range(100):
            actors.step(.02, robot)
        self.assertEqual(p.wait_event["restarts"], 1)
        gap = np.linalg.norm(actors.find("guide")["p"]-robot)
        self.assertGreater(gap, 2.6)
        self.assertLessEqual(gap, 2.6 + .9*.02)

    def test_start_requires_clearance(self):
        p = Play.__new__(Play)
        p.i = 0
        p.cooperative_guide = True
        p.sim = SimpleNamespace(plane_xy=lambda: np.zeros(2))
        p.stage = SimpleNamespace(actors=Actors([person("guide", [[1.8, 0.0]] * 2)]))
        p.stage.actors.guide_plan = SimpleNamespace(segment=lambda a, b: False)
        self.assertEqual(p._guide([1.0, 0.0]), "blocked start")


if __name__ == "__main__":
    unittest.main()


def test_occupied_corner():
    guide = person("guide", [[2., 0.], [2.4, 0.], [3.2, 0.]])
    other = person("walker", [[2.7, 0.], [5., 0.]])
    a = Actors([guide, other])
    p = a.guide_plan = SimpleNamespace(passes=[], corridor=lambda u, v: True)
    g = a.find("guide")
    for _ in range(49):
        assert not a._occupied_corner(guide, g, .02, .4)
    assert a._occupied_corner(guide, g, .02, .4)
    assert len(p.passes) == 1
    assert p.passes[0]["after_s"] == 1.
    p.corridor = lambda u, v: False
    assert not a._occupied_corner(guide, g, 1., .4)
    a.find("walker")["here"] = False
    p.corridor = lambda u, v: True
    assert not a._occupied_corner(guide, g, 1., .4)
    a.find("walker")["here"] = True
    g["i"] = 2
    assert not a._occupied_corner(guide, g, 1., .4)
