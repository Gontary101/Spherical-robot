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

    def test_wait_for_throw(self):
        stage = play.Stage.__new__(play.Stage)
        stage.actors = self.make()
        stage.throw_log = dict(geometry_margin_m=.02, delays=[])
        stage.full = True
        walker = stage.actors.dyn[0]
        launches = []
        sim = SimpleNamespace(plane_xy=lambda: [10.5, 3.4],
                              s=dict(v=.45, yaw=0., pos=np.array([10.5, 3.4, .77])),
                              throw=lambda name, speed: not launches.append((name, speed)))
        # A currently clear line that the walker could enter in flight.
        walker["p"][:] = [11.4, 5.4]
        self.assertFalse(stage.ball_hits(dict(speed=5.), sim, None, 12.))
        self.assertEqual(stage.throw_log["delays"], [dict(t=12., pedestrian="walker")])
        self.assertFalse(launches)
        walker["p"][:] = [14.1, 5.4]
        with patch("flight_clearance.obstruction", return_value=None):
            self.assertTrue(stage.ball_hits(dict(speed=5.), sim, None, 12.1))
        self.assertEqual(launches, [("ball0", 5.)])

    def test_swept_flight(self):
        stage = play.Stage.__new__(play.Stage)
        stage.actors = self.make()
        walker = stage.actors.dyn[0]
        rng = np.random.default_rng(433)
        t = np.linspace(0., .8, 4001)
        radius = .45 + 1.1*(t+.02)
        for _ in range(150):
            yaw = rng.uniform(-np.pi, np.pi)
            speed = rng.uniform(-.6, .6)
            walker["p"] = rng.uniform(-4., 4., 2)
            s = dict(v=speed, yaw=yaw, pos=np.zeros(3))
            u = np.exp(1j*yaw)
            path = u*(1j*(4.-5.*t) + speed*t)
            gap = np.abs(path - complex(*walker["p"])) - radius
            self.assertEqual(bool(stage._throw_obstruction(s, 5.)), gap.min() <= 0.)

    def test_ballistic_geometry(self):
        import mujoco as mj
        import flight_clearance as flight
        model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
        <body name="base"><freejoint/><geom type="sphere" size=".3"/></body>
        <body name="ball0" pos="5 6 1"><freejoint/><geom name="ball0_0" type="sphere" size=".11" pos="0 0 .11"/></body>
        <geom name="wall" type="box" pos="0 4 1" size=".1 .1 1"/>
        <geom name="rail" type="box" pos="1 2 1.5" size=".4 .02 .2"/>
        <geom name="floor" type="plane" size="1 1 .1"/>
        </worldbody></mujoco>""")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        before = data.geom_xpos.copy()
        sim = SimpleNamespace(s=dict(yaw=0., v=.4, pos=np.array([0., 0., .5])),
                              r=SimpleNamespace(m=model, d=data))
        self.assertEqual(flight.obstruction(sim, 5., .02)["geom"], "wall")
        sim.s["pos"][0] = 1.
        self.assertEqual(flight.obstruction(sim, 5., .02)["geom"], "rail")
        sim.s["pos"][0] = 2.
        self.assertIsNone(flight.obstruction(sim, 5., .02))
        np.testing.assert_array_equal(before, data.geom_xpos)
