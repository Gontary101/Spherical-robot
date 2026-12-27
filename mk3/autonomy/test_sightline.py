"""Partial occlusion cannot renew a sighting from a background edge."""
from types import SimpleNamespace
import math
import unittest

import numpy as np
from cluster_gates import standing_edge_gate


class PartialOcclusion(unittest.TestCase):
    def setUp(self):
        self.target = SimpleNamespace(x=np.array([3., 0., .05, -.02]), far=1., person=True,
                                      seen=7.6, still=2., r=.25)
        self.other = SimpleNamespace(x=np.array([1.5, .28, 0., -.6]), person=True, seen=8.1,
                                     r=.25, far=1., still=.3)
        self.allowed = np.array([[True, True, False], [False, True, True]])

    def gate(self, n=6, fixed=4):
        mask = np.arange(n*3) < fixed
        members = np.arange(n*3).reshape((3, n))
        return standing_edge_gate(self.allowed, [self.target, self.other],
                                  8.2, np.zeros(3), members, mask)

    def test_only_background_assignment_is_rejected(self):
        original = self.allowed.copy()
        expected = np.array([[False, True, False], [False, True, True]])
        np.testing.assert_array_equal(self.gate(), expected)
        np.testing.assert_array_equal(self.gate(n=5, fixed=3), expected)
        np.testing.assert_array_equal(self.allowed, original)
        np.testing.assert_array_equal(self.target.x, [3., 0., .05, -.02])
        self.assertEqual(self.target.seen, 7.6)

    def test_four_new_returns_at_range_are_not_shelf_evidence(self):
        self.assertTrue(self.gate(n=4, fixed=0)[0, 0])

    def test_compact_new_patch_survives(self):
        np.testing.assert_array_equal(self.gate(fixed=3), self.allowed)

    def test_no_partial_obstruction(self):
        for x, y in ((1.5, .38), (3.4, 0.), (2.6, .1), (-1., .1)):
            self.other.x[:2] = [x, y]
            np.testing.assert_array_equal(self.gate(), self.allowed)

    def test_no_fresh_blocker_or_unproven_pedestrian(self):
        for obj, attr, value in ((self.other, "seen", 8.), (self.other, "person", False),
                                 (self.target, "far", .4), (self.target, "still", .9),
                                 (self.target, "person", False)):
            old = getattr(obj, attr)
            setattr(obj, attr, value)
            np.testing.assert_array_equal(self.gate(), self.allowed)
            setattr(obj, attr, old)
        self.target.x[2] = .42
        np.testing.assert_array_equal(self.gate(), self.allowed)


class Passing(unittest.TestCase):
    def setUp(self):
        self.nav = SimpleNamespace(SLOW=.25, sure=True, p2m=object(), prior=object(),
                                   view=object(), low=False, deaf=[], pos=np.zeros(3))
        self.q = dict(id=7, x=np.array([3., 0.]), t=10.)

    def approaching(self, who=8, x=3.3, y=.4, vx=-.8, vy=0., age=0.):
        from follow_visibility import yield_to_oncoming
        self.nav.people = [(who, x, y, vx, vy, .05, .2, .25, age)]
        return yield_to_oncoming(self.nav, self.q, 10.)

    def test_wait_requires_a_plausible_crossing(self):
        for opt in (dict(who=7), dict(age=.1), dict(x=1.), dict(x=5.), dict(y=1.5),
                    dict(vx=.8), dict(vx=0., vy=-1.), dict(vx=-.4)):
            self.assertFalse(self.approaching(**opt))
        self.assertTrue(self.approaching())

    def test_no_wait_without_registration_or_new_observations(self):
        for attr, value in (("sure", "provisional"), ("p2m", None), ("view", None),
                            ("low", True), ("deaf", ["lidar"]), ("prior", None)):
            before = getattr(self.nav, attr)
            setattr(self.nav, attr, value)
            self.assertFalse(self.approaching())
            setattr(self.nav, attr, before)
        self.q["t"] = 9.9
        self.assertFalse(self.approaching())
        self.assertNotIn("yield_for", self.q)


class Bend(unittest.TestCase):
    def setUp(self):
        self.nav = SimpleNamespace(sure=True, prior=object(), p2m=object(), deaf=[], low=False,
                                   pos=np.zeros(3), view=SimpleNamespace(clearance=self.room))
        self.q = dict(t=4., x=np.array([0., 3.]), trail=list(np.array([
            [2., 1.5], [1.5, 2.], [1., 2.4], [.4, 2.7], [0., 3.]])))

    def room(self, x, y, angle, edges=False):
        self.assertTrue(edges)
        return .07 if x == 2. else .03

    def choose(self, fenced=None):
        from follow_visibility import visible_bend
        if fenced is None:
            fenced = lambda a, b: a[0] == b[0] == 0.
        return visible_bend(self.nav, self.q, 4., fenced)

    def test_intermediate_goal_is_an_observed_turn(self):
        point = self.choose()
        np.testing.assert_array_equal(point, [2., 1.5])
        self.assertIsNot(point, self.q["trail"][0])

    def test_no_shortcut_between_disconnected_sightings(self):
        self.q["trail"].pop(1)
        self.assertIsNone(self.choose())

    def test_both_legs_required(self):
        self.assertIsNone(self.choose(lambda a, b: False))
        self.assertIsNone(self.choose(lambda a, b: a[0] == 0.))
        self.assertIsNone(self.choose(lambda a, b: b[0] == 0.))

    def test_no_close_approach_or_uncertain_footprint(self):
        for clearance in (.059, float("nan"), .07):
            self.nav.view.clearance = lambda *a, **k: clearance if a[0] in (1., 2.) else 0.
            if clearance == .07:
                # The only clear measured point is too close to the guide.
                self.q["trail"].pop(0)
            self.assertIsNone(self.choose())

    def test_only_on_a_fresh_registered_trail(self):
        self.nav.sure = "provisional"
        self.assertIsNone(self.choose())
        self.nav.sure = True
        self.q["t"] = 3.9
        self.assertIsNone(self.choose())


class GuidedDetour(unittest.TestCase):
    def setUp(self):
        self.nav = SimpleNamespace(sure=True, prior=object(), p2m=object(), deaf=False, low=False,
                                   pos=np.zeros(3), view=SimpleNamespace(clearance=self.room), guide_detour=True,
                                   trail=[(i/10., 0., 0., 0., 0.) for i in range(30, 41)])
        self.q = dict(id=17, t=4., x=np.array([0., 3.]), v=np.array([0., .5]),
                      was=[(3., np.array([0., 2.5])), (4., np.array([0., 3.]))], trail=list(np.array([
            [0., 0.], [.5, 0.], [1., 0.], [1., .6], [1., 1.2], [1., 1.8], [1., 2.4], [.5, 2.7], [0., 3.]])))
        self.rays = [((0., 0.), (1., 0.)), ((1., 0.), (1., 1.2)), ((1., 1.2), (0., 3.))]

    def room(self, x, y, angle, edges=False):
        self.assertTrue(edges)
        return .07 if y == 0. else .03

    def choose(self, t=4.):
        from follow_visibility import visible_bend
        return visible_bend(self.nav, self.q, t, lambda a, b: (tuple(a), tuple(b)) not in self.rays)

    def test_only_first_leg_is_a_goal(self):
        trail = self.nav.trail.copy()
        np.testing.assert_array_equal(self.choose(), [1., 0.])
        self.assertEqual(self.nav.trail, trail)
        self.assertEqual(self.q["detour_until"], 8.)

    def test_all_legs_must_be_visible(self):
        for i in range(3):
            leg = self.rays.pop(i)
            self.assertIsNone(self.choose())
            self.rays.insert(i, leg)

    def test_freshness_clearance_and_continuity(self):
        self.assertIsNone(self.choose(4.1))
        self.q["trail"].pop(1)
        self.assertIsNone(self.choose())

    def test_unknown_or_constricted_footprint(self):
        self.nav.view.clearance = lambda *a, **k: .059
        self.assertIsNone(self.choose())

    def test_never_select_an_old_station(self):
        self.q["trail"][0:3] = list(np.array([[1., 0.], [.5, 0.], [0., 0.], [.5, .3]]))
        self.assertIsNone(self.choose())

    def test_no_detour_during_degraded_navigation(self):
        for attr, value in (("sure", "provisional"), ("deaf", True), ("view", None),
                            ("low", True), ("prior", None), ("p2m", None)):
            original = getattr(self.nav, attr)
            setattr(self.nav, attr, value)
            self.assertIsNone(self.choose())
            setattr(self.nav, attr, original)
        self.assertNotIn("detour_until", self.q)

    def test_no_detour_during_shared_pause_or_short_history(self):
        for velocity in (0., .34, math.nan):
            self.q["v"][1] = velocity
            self.assertIsNone(self.choose())
        self.q["v"][1] = .5
        self.q["was"].pop(0)
        self.assertIsNone(self.choose())
        self.q["was"].clear()
        self.assertIsNone(self.choose())
        self.assertNotIn("detour_until", self.q)

    def test_short_pause_does_not_cancel_an_active_turn(self):
        self.assertIsNotNone(self.choose())
        self.q["t"] = 4.1
        self.q["v"][1] = 0.
        self.assertIsNotNone(self.choose(4.1))
        self.assertEqual(self.q["detour_until"], 8.)

    def wait_at(self, t):
        self.q["t"] = t
        self.q["v"][1] = 0.
        self.q["was"] = [(t - 1.1, self.q["x"]), (t, self.q["x"])]
        self.nav.trail = [(t - i/10., 0., 0., 0., 0.) for i in reversed(range(11))]

    def test_one_extension_for_a_guide_who_waited(self):
        self.assertIsNotNone(self.choose())
        self.wait_at(7.9)
        self.assertIsNotNone(self.choose(7.9))
        self.wait_at(8.3)
        self.assertIsNotNone(self.choose(8.3))
        self.assertEqual(self.q["detour_until"], 12.3)
        self.wait_at(12.2)
        self.assertIsNotNone(self.choose(12.2))
        self.wait_at(12.4)
        self.assertIsNone(self.choose(12.4))

    def test_reassociation_does_not_inherit_the_extension(self):
        self.assertIsNotNone(self.choose())
        self.q["id"] += 1
        self.wait_at(7.9)
        self.assertIsNotNone(self.choose(7.9))
        self.wait_at(8.1)
        self.assertIsNone(self.choose(8.1))

    def test_no_extension_for_an_old_or_different_track(self):
        self.assertIsNotNone(self.choose())
        self.wait_at(8.1)
        self.assertIsNone(self.choose(8.1))
        self.q["detour_recheck"] = 8., 14
        self.assertIsNone(self.choose(8.1))
        self.q["detour_recheck"] = 8., 17
        self.nav.view.clearance = lambda *a, **k: .059
        self.assertIsNone(self.choose(8.1))

    def test_only_after_a_full_second_of_standstill(self):
        self.nav.trail.pop(0)
        self.assertIsNone(self.choose())
        self.nav.trail.insert(0, (3., .10, 0., 0., 0.))
        self.assertIsNone(self.choose())

    def test_expires_and_default_is_unchanged(self):
        self.nav.guide_detour = False
        self.assertIsNone(self.choose())
        self.nav.guide_detour = True
        self.assertIsNotNone(self.choose())
        self.q["t"] = 8.1
        self.assertIsNone(self.choose(8.1))
