"""The skate target may only shape differential steering torque."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from play import Play
from stack import Autonomy
import wbc


class LandingSlide(unittest.TestCase):
    def test_interval_and_reflection(self):
        for vy in (-.6, -.2, 0., .2, .6):
            for rate in (-1.6, -.5, .5, 1.6):
                for demand in (-50., 0., 50.):
                    torque = wbc.steer_for_slide(demand, .5, .4, vy, rate)
                    self.assertAlmostEqual(torque, -wbc.steer_for_slide(-demand, .5, .4, -vy, -rate))
                    future = rate + .04 * torque / .45
                    self.assertLessEqual(abs(vy + .5 * future), max(.4, abs(vy)) + 1e-12)
                    if abs(vy) > .4:
                        self.assertLessEqual(vy * future, 1e-12)

    def test_overrun(self):
        self.assertAlmostEqual(wbc.steer_for_slide(2., .5, .4, .0, .5), 2.)
        self.assertAlmostEqual(wbc.steer_for_slide(2., .5, .4, .0, .8), 0.)
        self.assertAlmostEqual(wbc.steer_for_slide(2., .5, .4, .0, 1.6), -9.)

    def test_support_only(self):
        import model
        state = model.Robot(model.build_xml()).state()
        state.update(w=1.6, vy=.1, v=.4, qF=wbc.STOW + .75, qR=wbc.STOW + .75)
        ref = wbc.Ref(v=.4, a=-1., w=1.8)
        ref.hover = .02

        def step(enable, brake=False):
            controller = wbc.WBC()
            if enable:
                controller.p.landing_slide = .4
            controller.brake = brake
            with patch.object(controller, "friction"):
                return controller.step(state, ref, .002)

        with patch.object(wbc, "steer_for_slide", wraps=wbc.steer_for_slide) as steer:
            control, limited = step(False), step(True)
            steer.assert_called_once()
            self.assertNotEqual(control[1]-control[0], limited[1]-limited[0])
            self.assertAlmostEqual(sum(control[:2]), sum(limited[:2]))
            self.assertEqual(tuple(step(True, True)), tuple(step(False, True)))
            ref.lift = (.2, None)
            self.assertEqual(tuple(step(True)), tuple(step(False)))
            ref.lift, ref.hover = (None, None), None
            self.assertEqual(tuple(step(True)), tuple(step(False)))
            steer.assert_called_once()

    def test_switch_and_reset(self):
        job = Play.__new__(Play)
        job.full, job.stage = True, SimpleNamespace(log=[])
        job.sim = SimpleNamespace(t=2., ll=SimpleNamespace(wbc=wbc.WBC()))
        job.nav = Autonomy()
        self.assertFalse(job.nav.guard_split_clusters)
        self.assertIsNone(job.sim.ll.wbc.p.landing_slide)
        for value in (0., -1., 1.1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                job.set_landing_slide(value)
        job.set_landing_slide(.4)
        job.sim.ll.wbc.reset()
        self.assertEqual(job.sim.ll.wbc.p.landing_slide, .4)
        self.assertIsNone(wbc.Params().landing_slide)
        job.full = False
        with self.assertRaises(ValueError):
            job.set_landing_slide(.4)
        job.enable_split_guard()
        self.assertTrue(job.nav.guard_split_clusters)
        self.assertFalse(Autonomy().guard_split_clusters)

    def test_turn_landing_scale(self):
        for fall in (.22, .45, .90):
            self.assertEqual(wbc.turn_approach(fall, .22, 0.), fall)
            previous = fall
            for speed in (.08, .15, .20, .30, .40, 1.):
                out = wbc.turn_approach(fall, .22, speed)
                self.assertEqual(out, wbc.turn_approach(fall, .22, -speed))
                self.assertTrue(.5*fall <= out < fall)
                self.assertLessEqual(out, previous)
                previous = out
            self.assertEqual(out, .5*fall)

    def test_turn_landing_scope(self):
        import model
        state = model.Robot(model.build_xml()).state()
        state.update(w=-.36, vy=.0137, v=.0915, qF=3.358, qR=3.4)
        ref = wbc.Ref(v=.06, a=-1., w=-.427)
        ref.hover = .016

        def step(enable, brake=False, supported=False):
            controller = wbc.WBC()
            controller.p.turn_landing = enable
            controller.brake = brake
            controller.touch[0] = supported
            with patch.object(controller, "friction"):
                return tuple(controller.step(state, ref, .002))

        with patch.object(wbc, "turn_approach", wraps=wbc.turn_approach) as select:
            ref_tau, tau = step(False), step(True)
            select.assert_called_once()
            self.assertEqual(tau[:2], ref_tau[:2])
            self.assertEqual(tau[3], ref_tau[3])
            self.assertNotEqual(tau[2], ref_tau[2])
            self.assertEqual(step(True, True), step(False, True))
            self.assertEqual(step(True, supported=True), step(False, supported=True))
            state["v"] = .35
            self.assertEqual(step(True), step(False))
            state["v"] = .10
            ref.hover = None
            self.assertEqual(step(True), step(False))
            select.assert_called_once()

    def test_new_switches_independent(self):
        job = Play.__new__(Play)
        job.full, job.stage = True, SimpleNamespace(log=[])
        job.sim = SimpleNamespace(t=2., ll=SimpleNamespace(wbc=wbc.WBC()))
        job.nav = Autonomy()
        job.nav.tracker = SimpleNamespace()
        job.enable_merge_guard()
        job.enable_turn_landing()
        job.enable_merge_guard()
        job.enable_turn_landing()
        self.assertEqual(len(job.stage.log), 2)
        self.assertTrue(job.nav.tracker.guard_merged_clusters)
        self.assertTrue(job.nav.guard_merged_clusters)
        self.assertFalse(Autonomy().guard_merged_clusters)
        self.assertFalse(job.nav.guard_split_clusters)
        self.assertTrue(job.sim.ll.wbc.p.turn_landing)
        self.assertFalse(wbc.Params().turn_landing)
        self.assertIsNone(job.sim.ll.wbc.p.landing_slide)
