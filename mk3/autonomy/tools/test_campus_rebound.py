"""Small independent checks on the passive, extended football observation."""
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

from campus_impulse import Observer
from campus_rebound import OBSERVER, Rebound


class ReboundTest(unittest.TestCase):
    def setUp(self):
        model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <geom name="floor" type="plane" size="1 1 .1"/>
          <body pos="0 0 .109"><freejoint/>
            <geom name="ball0_0" type="sphere" size=".11" mass=".43"/>
          </body></worldbody></mujoco>""")
        self.r = r = SimpleNamespace(m=model, d=mj.MjData(model))
        mj.mj_step(r.m, r.d)
        self.accepted = []
        meter = self.meter = SimpleNamespace(t0=0.)
        # Use the actual primary observer methods without a campus mesh.
        p = self.primary = Observer.__new__(Observer)
        p.meter, p.start, p.seen, p.q, p.v = meter, 0., 0, 0, 0
        p.i = model.geom("ball0_0").id
        p.trial = SimpleNamespace(sim=SimpleNamespace(r=r), stage=SimpleNamespace(log=[]))
        p.sample = lambda: (float(r.d.time), None, None, None, None, None)
        p.accept = lambda *a: self.accepted.append(a)
        p.data = dict(event_s=0., steps=[], samples=0, observer_sha256=OBSERVER)
        meter._sample_contacts, meter._accept_contacts = p.capture, p.commit
        self.extra = Rebound(meter, r)

    def test_rejection_and_primary_agreement(self):
        self.r.sample_contacts()  # rejected integration trial
        self.meter._accept_contacts(*self.r.sample_contacts())
        self.assertEqual(len(self.accepted), 1)
        report = self.extra.report(self.primary.data)
        self.assertEqual(len(report["steps"]), 1)
        c, = report["steps"][0]["contacts"]
        self.assertEqual(c["other"], "floor")
        self.assertGreater(c["normal_N"], 0.)
        np.testing.assert_allclose(c["force_N"], [0., 0., c["normal_N"]])

    def test_extension_cannot_change_primary_rows(self):
        for t in (1.1, 1.102, 2.21, 5., 5.002):
            self.r.d.time = t
            self.meter._accept_contacts(*self.r.sample_contacts())
        report = self.extra.report(self.primary.data)
        self.assertEqual(report["samples"], 5)
        self.assertEqual(report["primary_steps"], 1)
        self.assertEqual([x["t"] for x in report["steps"]], [1.1, 1.102, 2.21, 5.])
        self.primary.data["steps"][0]["v"][1] = 123.
        with self.assertRaises(ValueError):
            self.extra.report(self.primary.data)

    def test_no_launch(self):
        self.primary.data["event_s"] = None
        self.meter._accept_contacts(*self.r.sample_contacts())
        self.assertEqual(self.extra.report(self.primary.data)["steps"], [])


class BalanceTest(unittest.TestCase):
    def trace(self):
        # A vertical free flight, a brief force, then free flight again.
        steps = []
        speed = 0.
        for i in range(1, 2501):
            contacts = []
            if i in (370, 1110):
                contacts.append(dict(normal=[0., 0., 1.], normal_N=430., depth_m=.0001,
                                     force_N=[0., 0., 430.], tangential_N=[0., 0., 0.], other="capL"))
                speed += 2.
            speed -= .002*9.81
            steps.append(dict(t=10.+.002*i, h=.002, passive=[0.]*6, applied=[0.]*6,
                              q=[0., 0., 0., 1., 0., 0., 0.], v=[0., 0., speed, 0., 0., 0.],
                              contacts=contacts))
        return dict(event_s=10., mass_kg=.43, offset_m=[0., 0., .11002], geometry_m=[0., 0., .11002],
                    gravity=[0., 0., -9.81], damping=[0.]*6, armature=[0.]*6, steps=steps)

    def test_both_intervals(self):
        from campus_rebound_audit import series
        checked = series(self.trace(), 12.24)
        self.assertEqual(len(checked["episodes"]), 2)
        for hit in checked["episodes"]:
            self.assertAlmostEqual(hit["normal_Ns"], .86)
            np.testing.assert_allclose(hit["impulse_Ns"], [0., 0., .86])

    def test_missing_late_row(self):
        from campus_rebound_audit import series
        trace = self.trace()
        del trace["steps"][1109]
        with self.assertRaisesRegex(ValueError, "time series"):
            series(trace, 12.24)

    def test_unobserved_second_kick(self):
        from campus_rebound_audit import series
        trace = self.trace()
        trace["steps"][1109]["contacts"].clear()
        with self.assertRaisesRegex(ValueError, "unbalanced"):
            series(trace, 12.24)

    def test_impulse_on_free_flight(self):
        from campus_rebound_audit import series
        trace = self.trace()
        trace["steps"][900]["applied"][1] = .1
        with self.assertRaisesRegex(ValueError, "external"):
            series(trace, 12.24)
