"""Analytic single-contact and corrupt-trace controls on both telemetry clocks."""
import json
from pathlib import Path
import unittest

import numpy as np

import campus_balance as cb
import campus_replay as cr


class Impact(unittest.TestCase):
    def setUp(self):
        pair = "capL / ball0_0"
        self.strike = dict(touch={pair: [.742, .742, .002]}, onsets={pair: [[.742, .742, 430., .86]]},
                           events=[dict(t=0., event="ball_hits", zone="square")])
        p = np.array([0., 4., 1.])
        v = np.array([0., -5., 3.549])
        steps, fine = [], []
        for i in range(1, 551):
            contacts = []
            v[2] -= .002*9.81
            if i == 371:
                # A force entirely between the 100 Hz telemetry checks.
                contacts.append(dict(normal=[0., 1., 0.], normal_N=430., other="capL",
                                     force_N=[0., 430., 43.], tangential_N=[0., 0., 43.], depth_m=.002))
                v += [0., 2., .2]
            p += .002*v
            q = [*p, 1., 0., 0., 0.]
            fine.append([i/500, *np.round(q, 5)])
            steps.append(dict(t=i/500, h=.002, q=q, v=[*v, 0., 0., 0.], passive=[0.]*6, applied=[0.]*6,
                              contacts=contacts))
        self.rec = dict(fine=dict(ball0=fine))
        record = dict(part="capL", first_s=.742, last_s=.742, peak_N=430., first40ms_Ns=.86)
        hit = dict(thing="ball0_0", first_s=.742, last_s=.742, records=[record])
        self.trace = dict(steps=steps, start_s=0., event_s=0., contacts=[hit], gravity=[0., 0., -9.81],
                          mass_kg=.43, geometry_m=[0., 0., .11002], offset_m=[0., 0., .11002],
                          armature=[0.]*6, damping=[0.]*6)

    def verify(self):
        return cb.balance(self.trace, "test", self.strike, self.rec)

    def test_components(self):
        proof = self.verify()
        self.assertEqual(proof["accepted_steps"], 1)
        np.testing.assert_allclose(proof["normal_Ns"], [0., .86, 0.])
        np.testing.assert_allclose(proof["tangential_Ns"], [0., 0., .086])
        np.testing.assert_allclose(proof["gravity_Ns"], [0., 0., -.0084366])
        self.assertLess(proof["residual_norm_Ns"], proof["bound_Ns"])
        self.assertEqual(proof["geometric_bound_Ns"], 0.)
        self.assertEqual(cb.balance(self.trace, "test", self.strike), proof)
        json.dumps(proof, allow_nan=False)

    def test_force(self):
        self.trace["steps"][370]["contacts"][0].update(tangential_N=[0., 0., 0.], force_N=[0., 430., 0.])
        with self.assertRaisesRegex(ValueError, "substep"):
            self.verify()

    def test_false_normal(self):
        c = self.trace["steps"][370]["contacts"][0]
        c.update(tangential_N=[0., 40., 43.], normal_N=390.)
        with self.assertRaisesRegex(ValueError, "components"):
            self.verify()

    def test_prior_bounce(self):
        self.trace["steps"][120]["contacts"] = [dict(other="wall")]
        with self.assertRaisesRegex(ValueError, "multiple impacts"):
            self.verify()

    def test_fine(self):
        self.rec["fine"]["ball0"][300][1] += .00001
        with self.assertRaisesRegex(ValueError, "fine trajectory"):
            self.verify()

    def test_gap(self):
        del self.trace["steps"][120]
        with self.assertRaisesRegex(ValueError, "incomplete accepted"):
            self.verify()

    def test_onset(self):
        self.trace["contacts"][0]["records"][0]["first40ms_Ns"] = .85
        self.strike["onsets"]["capL / ball0_0"][0][3] = .85
        with self.assertRaisesRegex(ValueError, "integral"):
            self.verify()

    def test_refined(self):
        mission = dict(on=[dict(event="ball_hits", zone="square", speed=5., mass=.43)])
        score = dict(touches=[], events=self.strike["events"])
        touch, onsets = self.strike["touch"], self.strike["onsets"]
        hit, _ = cr.ball_contacts(score, touch, onsets, mission)
        self.assertTrue(hit["refined_only"])
        self.assertEqual(hit["touches"], [])
        self.assertEqual(score["touches"], [])
        with self.assertRaisesRegex(ValueError, "impact.json"):
            cr.attest(dict(touch=touch, onsets=onsets), score, mission, None)
        touch["capL / ball0_0"][1] = .75
        onsets["capL / ball0_0"][0][1] = .75
        self.assertFalse(cr.ball_contacts(score, touch, onsets, mission)[0]["verified"])

    def test_observer_hash(self):
        self.assertEqual(cr.sha(Path(cb.__file__).with_name("campus_impulse.py")), cb.OBSERVER)
