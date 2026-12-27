"""Small independent checks on the optional guide route."""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from play import Actors, Play, PERSON, person
import quarterworld as Q
from guide_clearance import GuidePlan


def fixture():
    occ = np.zeros((80, 100), bool)
    chair = dict(name="chairA", type="box", pos=[5., 4., .4], size=[.4, .2, .4],
                 yaw=math.pi / 4, dyn=True)
    return SimpleNamespace(prior=dict(occ=occ, cell=.1, origin=(0., 0.)),
                           G=[chair], ground=lambda x, y: 0.)


class GuideCase(unittest.TestCase):
    def test_street_furniture(self):
        from lane_clearance import steer
        w = fixture()
        w.G = [dict(name="cabinet", type="box", pos=[5., 4., .7], size=[.22, .45, .4], dyn=True)]
        actors = Actors([person("person1", [(4.25, 4.), (4.25, 6.)])])
        actors.lane_plan = GuidePlan(w, PERSON[0])
        actors.street_event = dict(holds=0, steers=0)
        p = actors.dyn[0]
        goal = np.array([0., 1.])
        robot = np.array([8., 7.])
        np.testing.assert_array_equal(steer(actors, p, goal, goal, robot, street=True), goal)
        self.assertEqual(actors.street_event["steers"], 0)
        u = np.array([1., 0.])
        self.assertFalse(actors.lane_plan.segment(p["p"], p["p"]+.35*u))
        alternate = steer(actors, p, u, goal, robot, street=True)
        self.assertEqual(actors.street_event["steers"], 1)
        self.assertTrue(actors.lane_plan.segment(p["p"], p["p"]+.35*alternate))
        actors.ground_ball = p["p"] + .5*alternate
        actors.ball_off = .45
        alternate = steer(actors, p, u, goal, robot, street=True)
        self.assertGreaterEqual(math.dist(p["p"]+.35*alternate, actors.ground_ball), actors.ball_off)
        near = np.array([3.5, 4.])
        np.testing.assert_array_equal(steer(actors, p, u, goal, near, street=True), np.zeros(2))
        self.assertEqual(p["wait"], .30)
        self.assertEqual(actors.street_event["holds"], 1)

    def test_wait_for_room_to_overtake_before_turnaround(self):
        from lane_clearance import wait_before_passing

        def walker(end, ahead, velocity):
            actors = Actors([person("lane0", [(2., 4.), (end, 4.)], .8)])
            actors.lane_event = dict(holds=0)
            actors.overtake = dict(holds=0)
            state = actors.dyn[0]
            for i in range(21):
                robot = np.array([2. + ahead + velocity * (i - 20) * .02, 4.])
                self.assertEqual(actors.overtake["holds"], 0)
                wait_before_passing(actors, state, actors.specs[0], robot, .02)
            self.assertEqual(actors.lane_event["holds"], actors.overtake["holds"])
            return state["wait"]

        self.assertEqual(walker(4., 1.1, .40), .30)
        self.assertEqual(walker(4., 1.1, .0), 0.)
        self.assertEqual(walker(4., 1.1, -.40), 0.)
        self.assertEqual(walker(4., -.8, .40), 0.)
        self.assertEqual(walker(10., 1.1, .40), 0.)
        self.assertEqual(walker(5., 1., .2), 0.)

    def test_occupied_turnaround(self):
        from lane_clearance import steer
        actors = Actors([person("lane0", [(2., 4.), (3., 4.)], .8)])
        actors.lane_plan = GuidePlan(fixture(), PERSON[0])
        actors.lane_event = dict(holds=0, steers=0)
        actors.lane_queue = dict(holds=0)
        state = actors.dyn[0]
        u = np.array([1., 0.])
        target = actors.specs[0]["path"][1].copy()
        stopped = steer(actors, state, u, u, np.array([3.35, 4.]))
        np.testing.assert_array_equal(stopped, np.zeros(2))
        np.testing.assert_array_equal(actors.specs[0]["path"][1], target)
        self.assertEqual(state["i"], 1)
        self.assertEqual(actors.lane_event["holds"], 1)
        # Clear destination, robot to the rear or already alongside.
        for xy in ([3.35, 4.65], [.8, 4.], [2.91, 4.]):
            steer(actors, state, u, u, np.array(xy))
        self.assertEqual(actors.lane_queue["holds"], 1)
        np.testing.assert_array_equal(steer(actors, state, u, u, np.array([4., 4.])), u)

    def test_preferred_side_still_checks_the_route(self):
        from lane_clearance import steer
        actors = Actors([person("lane0", [(2., 4.), (3., 4.)], .8)])
        actors.lane_plan = GuidePlan(fixture(), PERSON[0])
        actors.lane_event = dict(holds=0, steers=0)
        actors.street_event = dict(holds=0, steers=0)
        actors.body = 0., False
        state = actors.dyn[0]
        robot = np.array([3.35, 4.])
        toward = np.array([1., 0.])
        step = .8*toward
        state["side"] = 1.
        np.testing.assert_array_equal(steer(actors, state, step, toward, robot), step)
        actors.lane_pass = dict(proposals=0)
        np.testing.assert_array_equal(steer(actors, state, step, toward, robot, street=True), step)
        for side in (-1., 1.):
            state["side"] = side
            direction = steer(actors, state, step, toward, robot)
            self.assertAlmostEqual(np.linalg.norm(direction), .8)
            self.assertGreater(direction[1]*side, 0.)
        state["side"] = 0.
        np.testing.assert_array_equal(steer(actors, state, step, toward, robot), step)
        self.assertEqual(actors.lane_pass["proposals"], 2)
        state["side"] = 1.
        actors.lane_plan.segment = lambda p, q: False
        np.testing.assert_array_equal(steer(actors, state, step, toward, robot), np.zeros(2))
        self.assertEqual(actors.lane_event["holds"], 1)

    def test_yield_only_when_the_chosen_corridor_is_closed(self):
        from lane_clearance import steer
        actors = Actors([person("lane0", [(2., 4.), (3., 4.)], .8),
                         person("lane1", [(3.5, 3.05), (2., 3.05)], .8)])
        actors.lane_plan = GuidePlan(fixture(), PERSON[0])
        actors.lane_event = dict(holds=0, steers=0)
        actors.lane_yield = dict(holds=0, steers=0)
        actors.body = 0., False
        state, other = actors.dyn
        robot = np.array([3.35, 4.])
        toward = np.array([1., 0.])
        step = .8*toward

        def propose():
            return steer(actors, state, step, toward, robot)

        state["side"] = 1.
        np.testing.assert_array_equal(propose(), step)
        actors.lane_plan.segment = lambda p, q: max(p[1], q[1]) < 4.6
        state["side"] = 0.
        np.testing.assert_array_equal(propose(), step)
        self.assertEqual(actors.lane_yield, dict(holds=0, steers=0))
        state["side"] = 1.
        other["here"] = True
        other["v"][:] = [-.8, 0.]
        np.testing.assert_array_equal(propose(), np.zeros(2))
        self.assertEqual(actors.lane_yield["holds"], 1)
        other["here"] = False
        velocity = propose()
        self.assertLess(velocity[1], 0.)
        self.assertAlmostEqual(np.linalg.norm(velocity), .8)
        self.assertEqual(actors.lane_yield, actors.lane_event)
        actors.lane_plan.segment = lambda p, q: False
        np.testing.assert_array_equal(propose(), np.zeros(2))
        self.assertEqual(actors.lane_yield, dict(holds=1, steers=1))

    def test_wait_before_reversing_a_stride(self):
        for name in ("lane0", "person1"):
            actors = Actors([person(name, [(2., 4.), (3., 4.)], .8)])
            actors.lane_plan = GuidePlan(fixture(), PERSON[0])
            event = dict(holds=0, steers=0)
            if name == "lane0":
                actors.lane_event = event
            else:
                actors.street_event = event
            state = actors.find(name)
            state["v"][:] = [-.8, 0.]
            robot = np.array([4., 1.])
            for _ in range(15):
                actors.step(.02, robot)
                np.testing.assert_array_equal(state["p"], [2., 4.])
            self.assertEqual(event["reversals"], 1)
            for _ in range(3):
                actors.step(.02, robot)
            self.assertGreater(state["p"][0], 2.)

    def test_initial_bookshop_path(self):
        from play import Stage
        p = Play.__new__(Play)
        p.i, p.stage, p.cooperative_guide = -1, Stage({}, [], True), True
        p.stage.actors.street_event = {}
        p.enable_aisle_priority()
        self.assertEqual(p.stage.log[-1]["event"], "bookshop priority")
        with self.assertRaises(ValueError):
            p.enable_aisle_priority()

    def test_bookshop_bays(self):
        from lane_clearance import bookshop_queue
        robot = np.array([4., 1.])
        for y, other, bay_y in ((7.1, 6.46, 8.1), (3.85, 7.8, 3.85)):
            route = person("person1", [(6.9, y), (6.9, 1.)], 1.05)
            actors = Actors([route, person("visitor", [(7., other)]*2)])
            actors.lane_plan = SimpleNamespace(segment=lambda a, b: True)
            actors.aisle_gate = dict(reservations=0, holds=0)
            state = actors.find("person1")

            def advance():
                before = state["p"].copy()
                queued = bookshop_queue(actors, state, route, robot, .02)
                self.assertLessEqual(math.dist(before, state["p"]), .021001)
                return queued

            for _ in range(220):
                self.assertTrue(advance())
            self.assertLess(math.dist(state["p"], (5.5, bay_y)), .002)
            actors.leave("visitor")
            for _ in range(120):
                if not advance():
                    break
            self.assertNotIn("queue", state)
            self.assertEqual(state["i"], 1)
            self.assertEqual(actors.aisle_gate["reservations"], 1)
            self.assertLess(math.dist(state["p"], (6.9, bay_y)), .002)

    def test_no_blocked_bay(self):
        from lane_clearance import bookshop_queue
        route = person("person1", [(6.9, 5.), (6.9, 8.1)])
        actors = Actors([route, person("visitor", [(7., 6.)]*2)])
        actors.lane_plan = SimpleNamespace(segment=lambda a, b: False)
        actors.aisle_gate = dict(reservations=0, holds=0)
        state = actors.find("person1")
        self.assertFalse(bookshop_queue(actors, state, route, np.array([4., 1.]), .02))
        self.assertNotIn("queue", state)

    def test_market_stall_bypass(self):
        w = fixture()
        w.G = [dict(name="stall", type="box", pos=[5., 3., .7], size=[1., .50, .4]),
               dict(name="stall2", type="box", pos=[8., 5.5, .7], size=[.7, .8, .4])]
        lane = person("lane1", [(2., 4.1), (9., 4.1)], 1., 0., False)
        other = person("walker", [(5., 4.1), (4., 4.)], start=20.)
        actors = Actors([lane, other])
        plan = actors.lane_plan = GuidePlan(w, PERSON[0])
        actors.lane_event = dict(holds=0, steers=0)
        x = actors.find("lane1")["p"]
        for _ in range(420):
            before = x.copy()
            actors.step(.02, np.array([3., 1.]))
            self.assertTrue(plan.segment(before, x))
            self.assertLessEqual(math.dist(before, x), .0200001)
            self.assertGreaterEqual(math.dist(x, actors.find("walker")["p"]), .62)
        self.assertLess(math.dist(x, lane["path"][-1]), .1)
        self.assertGreater(actors.lane_event["steers"], 0)
        self.assertFalse(w.prior["occ"].any())

    def test_isolated(self):
        world = fixture()
        p = GuidePlan(world, .24)
        self.assertTrue(p.p["occ"][43, 53])
        self.assertFalse(world.prior["occ"].any())
        self.assertFalse(np.shares_memory(world.prior["occ"], p.p["occ"]))

    def test_projected_corner_and_height(self):
        w = fixture()
        w.prior["h"] = np.zeros_like(w.prior["occ"], float)
        w.ground_names = {"ground"}
        w.G += [dict(name="cap", type="box", pos=[1.95, 2.54, 1.44], size=[.454, .06, .03]),
                dict(name="sky", type="box", pos=[3.5, 2.54, 2.5], size=[.1, .06, .03]),
                dict(name="ground", type="box", pos=[6., 3., 0.], size=[1., 1., .5])]
        p = GuidePlan(w, .24, full_height=True)
        self.assertTrue(p.p["occ"][24, 24])  # only 4 mm of the corner in this cell
        self.assertTrue(p.p["occ"][25, 24])
        self.assertFalse(p.p["occ"][25, 35])
        self.assertFalse(p.p["occ"][30, 60])
        self.assertFalse(w.prior["occ"].any())
        self.assertFalse(GuidePlan(w, .24).p["occ"][24, 24])

    def test_diagonal_bounds(self):
        w = fixture()
        w.prior["h"] = np.zeros_like(w.prior["occ"], float)
        w.ground_names = set()
        w.G += [dict(name="rib", type="box", pos=[2., 2., 1.2], size=[1., .02, .03], yaw=math.pi/4)]
        p = GuidePlan(w, .24, full_height=True)
        self.assertTrue(p.p["occ"][26, 26])
        self.assertFalse(p.p["occ"][13, 26])

    def test_guard(self):
        p = GuidePlan(fixture(), .24)
        self.assertTrue(p.allow(np.array([1., 1.]), np.array([1.02, 1.])))
        self.assertFalse(p.allow(np.array([4., 4.]), np.array([6., 4.])))
        self.assertEqual(p.holds, 1)

    def test_guide_reversing_stride(self):
        plan = GuidePlan(fixture(), .24)
        plan.stride = dict(pauses=0, held=0)
        a, b = np.array([1., 1.]), np.array([1.015, 1.])
        self.assertTrue(plan.allow(a, b))
        self.assertFalse(plan.allow(b, a))
        self.assertFalse(plan.allow(np.array([4., 4.]), np.array([6., 4.])))
        for _ in range(14):
            self.assertFalse(plan.allow(b, a))
        self.assertTrue(plan.allow(b, a))
        self.assertEqual(plan.stride, dict(pauses=1, held=15))
        self.assertEqual(plan.holds, 1)

    def test_no_shortcut(self):
        a, b, c = np.array([[4.1, 4.], [4.01, 4.], [4.4, 5.]])
        guide = person("guide", [a, b, c], .9, 0., False)
        actors = Actors([guide])
        plan = actors.guide_plan = GuidePlan(fixture(), .24)
        self.assertFalse(plan.segment(a, c))
        self.assertTrue(plan.segment(b, c))
        # Already within 10 cm of b, but turning now cuts the corner.
        for _ in range(80):
            actors.step(.02, np.array([2., 3.]))
        self.assertEqual(plan.holds, 0)
        self.assertLess(math.dist(actors.find("guide")["p"], c), .1)

    def test_detour(self):
        world = fixture()
        p = GuidePlan(world, .24)
        start = np.array([1., 4.])
        via = p.route(start, [9., 4.], [1., 1.])
        self.assertLess(math.dist(via[-1], [9., 4.]), .48)
        self.assertFalse(world.prior["occ"].any())
        for a, b in zip([start] + via, via):
            self.assertTrue(p.clear(np.linspace(a, b, 100)))

    def test_blocked_route_is_scored(self):
        p = Play.__new__(Play)
        p.i, p.help, p.done, p.verbose, p.cargo = -1, 0, [], False, {}
        p.steps = [dict(do="follow", place="blocked")]
        p.places = {"blocked": [7., 4., 0.]}
        p.nav = SimpleNamespace(state="idle")
        p.sim = SimpleNamespace(plane_xy=lambda: np.array([3.2, 4.]), s=dict(yaw=0.), t=0., path_len=0.)
        actor = person("guide", [[5., 4.]] * 2, .9, 0., False)
        p.stage = SimpleNamespace(actors=Actors([actor]), log=[])
        p.stage.actors.guide_plan = GuidePlan(fixture(), PERSON[0])
        p._begin()
        self.assertEqual(p.i, 1)
        self.assertEqual(p.help, 1)
        self.assertFalse(p.done[0]["ok"])
        self.assertIn("outside", p.done[0]["why"])
        self.assertEqual(p.stage.log[-1]["event"], "guide route blocked")

    def test_restart_beside_an_obstacle(self):
        # Recorded seed 0, café at 153.3 s. The next journey used to abort
        # on the very first 15 cm segment despite positive clearance.
        p = GuidePlan(Q.Quarter((18.4, -1.2), 0., False), PERSON[0])
        a = np.array([14.652588734926516, 2.6363205440909816])
        robot = np.array([13.227274207961049, 1.8014091157653254])
        self.assertFalse(p.clear(a, .0125))
        self.assertTrue(p.segment(a, np.array([14.75, 2.75])))
        b = [7.4, 25.6]
        via = p.route(a, b, robot)
        self.assertLess(math.dist(via[-1], b), .48)
        self.assertTrue(all(p.segment(x, y) for x, y in zip([a] + via, via)))

    def test_fresh_follow_only(self):
        for kind, step in (("trip", -1), ("follow", 0)):
            with self.assertRaises(ValueError):
                Play.enable_guide_clearance(SimpleNamespace(m=dict(kind=kind), i=step))
