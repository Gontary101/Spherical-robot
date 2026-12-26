"""One brief impact can occur between consecutive 100 Hz mission checks."""
from types import SimpleNamespace
import unittest

import contact_log


class ContactLog(unittest.TestCase):
    def test_short_impact(self):
        names = ["capL", "ball0_0", "ground", "person3"]
        model = SimpleNamespace(ngeom=4, geom=lambda i: SimpleNamespace(name=names[i]))
        sim = SimpleNamespace(r=SimpleNamespace(m=model), kind=[3, 1, 0, 2], t=495.)
        rows = {"capL / ball0_0": [[70.04125, 70.04975, 823.939, 4.7076]],
                "wheelL / ground": [[0., 95., 100., .03]]}
        meter = SimpleNamespace(out={"onsets": rows}, _forces=SimpleNamespace(elapsed=95.))
        score = dict(touches=[], score=dict(touches=0), passed=False)
        contact_log.attach(score, sim, meter)
        self.assertEqual(score["touches"], [])
        self.assertEqual(score["score"], {"touches": 0, "refined_touches": 1})
        self.assertFalse(score["passed"])
        self.assertEqual(score["contact_window_s"], [400., 495.])
        event, = score["refined_touches"]
        self.assertEqual(event["first_s"], 470.04125)
        self.assertEqual(event["last_s"], 470.04975)
        self.assertEqual(event["records"][0]["part"], "capL")
        self.assertEqual(rows["capL / ball0_0"][0][0], 70.04125)

    def test_rearm(self):
        rows = {"capL / crate": [[1., 1.5, 90., 1.], [3.51, 3.52, 50., .2]],
                "capR / crate": [[2.5, 2.505, 10., .01]], "armF / person3": [[2., 2.4, 6., .03]]}
        events = contact_log.physical_contacts(rows, {"crate", "person3"})
        self.assertEqual([x["thing"] for x in events], ["crate", "person3", "crate"])
        self.assertEqual(len(events[0]["records"]), 2)

    @staticmethod
    def sim():
        names = ["capL", "ball0_0", "ground", "person3"]
        model = SimpleNamespace(ngeom=4, geom=lambda i: SimpleNamespace(name=names[i]),
                                opt=SimpleNamespace(timestep=.002))
        robot = SimpleNamespace(m=model, d=SimpleNamespace(time=100., ncon=0),
                                refined_samples=[], sample_contacts=None)
        return SimpleNamespace(r=robot, kind=[3, 1, 0, 2], tick=None, t=100.)

    def test_no_recording(self):
        import play
        sim = self.sim()
        trial = play.Play.__new__(play.Play)
        trial.full, trial.sim = True, sim

        def run(*args):
            # Reject the coarse step with a person and accept only the two
            # short steps with the ball. Never change the original verdict.
            sim.r.refined_samples = [(100.002, {"capL / person3": 20.})]
            sim.r.refined_samples = [(100.001, {"capL / ball0_0": 100.}), (100.002, {})]
            sim.t = sim.r.d.time = 100.002
            sim.tick()
            return dict(score=dict(touches=0), touches=[], passed=False)

        trial._run = run
        score = trial.run(until=100.002)
        self.assertIsNone(sim.tick)
        self.assertIsNone(sim.r.sample_contacts)
        self.assertEqual(score["touches"], [])
        self.assertFalse(score["passed"])
        self.assertEqual(score["contact_window_s"], [100., 100.002])
        event, = score["refined_touches"]
        self.assertEqual(event["thing"], "ball0_0")
        self.assertAlmostEqual(event["records"][0]["first40ms_Ns"], .1)

    def test_legacy_observer(self):
        sim = self.sim()
        calls = []
        meter = SimpleNamespace(out={"forces": {"samples": 1}}, _sample_contacts=lambda: ("raw",),
                                _accept_contacts=lambda *x: calls.append(x))
        contact_log.observe_legacy(sim, meter)
        # A capture alone never records an event.
        sim.r.d.time = 100.002
        data = sim.r.sample_contacts()
        self.assertFalse(meter._obstacle_log.onsets)
        meter._accept_contacts(*data)
        self.assertEqual(calls, [("raw",)])
        sim.t = sim.r.d.time
        score = dict(score={})
        contact_log.attach(score, sim, meter)
        self.assertEqual(score["refined_touches"], [])
        self.assertEqual(meter.out, {"forces": {"samples": 1}})
        active = object()
        sim.r.sample_contacts = active
        contact_log.observe_legacy(sim, SimpleNamespace(out={"onsets": {}}))
        self.assertIs(sim.r.sample_contacts, active)

    def test_timing(self):
        log = contact_log.PulseLog(self.sim())
        for i in range(1, 23):
            log.accept(100.+.002*i, {"capL / ball0_0": 10. if i <= 20 else 30.})
        one, = log.onsets["capL / ball0_0"]
        self.assertEqual(one[:3], [.002, .044, 10.])
        self.assertAlmostEqual(one[3], .4)
        with self.assertRaises(ValueError):
            log.accept(100.048, {})

    def test_force_observation_leaves_physics_unchanged(self):
        import mujoco as mj
        import numpy as np
        model = mj.MjModel.from_xml_string("""<mujoco>
            <option timestep=".002"/><worldbody>
            <geom name="wall" type="plane" size="5 5 .01"/>
            <body pos="0 0 .099"><freejoint/>
            <geom name="cap" type="sphere" size=".1" mass=".4"/>
            </body></worldbody></mujoco>""")
        reference = mj.MjData(model)
        measured = mj.MjData(model)
        sim = SimpleNamespace(r=SimpleNamespace(m=model, d=measured, refined_samples=[]),
                              kind=[1, 3])
        log = contact_log.PulseLog(sim)
        forces = []
        for _ in range(10):
            mj.mj_step(model, reference)
            mj.mj_step(model, measured)
            log.tick()
            self.assertEqual(reference.ncon, 1)
            raw = np.zeros(6)
            mj.mj_contactForce(model, reference, 0, raw)
            forces.append(raw[0])
            np.testing.assert_array_equal(reference.qpos, measured.qpos)
            np.testing.assert_array_equal(reference.qvel, measured.qvel)
        event, = log.onsets["cap / wall"]
        self.assertEqual(event[:2], [.002, .02])
        self.assertGreater(event[2], 0.)
        self.assertAlmostEqual(event[2], max(forces))
        self.assertAlmostEqual(event[3], .002*sum(forces))
