"""The scripted strike is counted even when it is the only contact."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import campus_replay as cr


class Replay(unittest.TestCase):
    def test_fine_clock(self):
        from campus_flight import fine_motion
        rec = self.flight({})
        rec["fine"] = dict(ball0=[[.002*i, 0, 4-.01*i, .4, 1, 0, 0, 0, 0, 0, 0, 0, 0]
                                   for i in [0, 1, 2, 3, 4, 10, 11]])
        rec["dents"] = dict(ball0=[[.008, 1., 2., 3., 0., 0., 1., .001]])
        pair = "capR / ball0_0"
        rec["onsets"] = {pair:[[.008, .01, 3., .2], [.021, .04, 4., .1]]}
        info = fine_motion(rec, 450., 450.)
        self.assertEqual(info["samples"], 6)
        self.assertEqual(info["gaps"], 1)
        self.assertEqual(info["dents"][0]["time_s"], 450.008)
        self.assertAlmostEqual(info["first"]["velocity_m_s"][1], -5.)
        self.assertAlmostEqual(info["first"]["initial_xyz_m"][2], .51)
        self.assertEqual(info["incoming"][pair][0]["before"]["interval_s"], [450.004, 450.006])
        self.assertIsNone(info["incoming"][pair][1]["before"])
        with self.assertRaises(ValueError):
            fine_motion(rec, 449., 450.)

    def test_both_impact_observers(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            first, second = root/"original_impact.json", root/"impact.json"
            original = dict(source_sha256="movie", metrics_sha256="first")
            replay = dict(source_sha256="movie", metrics_sha256="second")
            trace = dict(recording_sha256="movie", steps=[dict(v=[0., .1, -.4])], samples=600)
            first.write_text(json.dumps(dict(trace, metrics_sha256="first")))
            second.write_text(json.dumps(dict(trace, metrics_sha256="second")))
            self.assertEqual(cr.paired_impacts(first, second, original, replay), cr.sha(first))
            with self.assertRaisesRegex(ValueError, "separate files"):
                cr.paired_impacts(first, first, original, replay)
            with self.assertRaisesRegex(ValueError, "another run"):
                cr.paired_impacts(first, second, replay, original)
            second.write_bytes(first.read_bytes())
            with self.assertRaisesRegex(ValueError, "same benchmark"):
                cr.paired_impacts(first, second, original)
            trace["steps"][0]["v"][1] += 1.e-12
            second.write_text(json.dumps(dict(trace, metrics_sha256="second")))
            with self.assertRaisesRegex(ValueError, "different accepted"):
                cr.paired_impacts(first, second, original, replay)

    def test_digest(self):
        for n in (0, 12, 1024, 1025, 20000):
            v = [{"z": i, "a": None} for i in range(n)]
            self.assertEqual(cr.canonical(v), hashlib.sha256(cr.encoded(v)).hexdigest())

    def test_benchmark(self):
        r = dict(score=dict(ms=2, wall=5., physics="full"), forces=1.)
        digest = cr.verdict(r)
        r["score"].update(ms=1, wall=10.)
        self.assertEqual(digest, cr.verdict(r))
        r["forces"] = 1.01
        self.assertNotEqual(digest, cr.verdict(r))

    def test_separate_run(self):
        info = dict(case="trial", manifest_sha256="index", reference_sha256="reference",
                    official_touches=0, columns=dict(tau="command"), verdict_sha256="verdict", ball_hits=None,
                    unintended_touches=[], unintended_refined=[], actor_overlaps={}, ball_geometry={}, issues=[],
                    metrics_sha256="m", source_sha256="source",
                    recording_file=dict(inode=[1, 2], path="a"), metrics_file=dict(inode=[1, 3], path="b"))
        self.assertTrue(cr.compare(info, info))
        replay = dict(info, metrics_sha256="n", recording_file=dict(inode=[1, 4], path="c"),
                      metrics_file=dict(inode=[1, 5], path="d"))
        self.assertFalse(cr.compare(info, replay))
        replay["columns"] = dict(tau="different")
        self.assertEqual(cr.compare(info, replay), ["columns"])

    @staticmethod
    def flight(start):
        t = [i/60 for i in range(60)]
        g = dict(name="ball0_0", type="sphere", body="ball0", mass=.43, size=[.11],
                 body_quat=[1, 0, 0, 0], pos=[0, 0, .11], body_pos=[0, 0, 0])
        poses = [[.4*x, 4-5*x, .3+3.549*x-4.905*x*x, 1, 0, 0, 0] for x in t]
        return dict(t=[round(431.8+x, 6) for x in t], geoms=[g], dyn=dict(ball0=poses),
                    bodies=dict(base=[[0, 0, 0, 1, 0, 0, 0]]*len(t)),
                    info=dict(start, who=["person"]*8, actors=list("abcdefgh")),
                    people=[[[10, 10, 0]]*8]*len(t))

    def test_miss(self):
        mission = dict(on=[dict(event="ball_hits", zone="square", speed=5., mass=.43)])
        score = dict(touches=[], events=[dict(event="ball_hits", t=431.8, zone="square")])
        ball, other = cr.ball_contacts(score, {}, {}, mission)
        self.assertTrue(ball["verified"])
        self.assertFalse(other)
        rec = self.flight({})
        geom = cr.ball_geometry(rec, ball)
        self.assertTrue(geom["launch"]["verified"])
        self.assertNotIn("incoming_m_s", geom)
        rec["dyn"]["ball0"][2] = rec["dyn"]["ball0"][1]
        self.assertFalse(cr.ball_geometry(rec, ball)["launch"]["verified"])
        self.assertFalse(cr.ball_contacts(score, {"capL / ball0_0": []}, {}, mission)[0]["verified"])
        score["events"].clear()
        self.assertFalse(cr.ball_contacts(score, {}, {}, mission)[0]["verified"])

    @patch.object(cr.campus_balance, "OBSTACLES", cr.campus_balance.digest([]))
    def test_proof_links(self):
        score = dict(touches=[], score=dict(touches=0), events=[dict(event="ball_hits", t=431.8, zone="square")])
        metrics = dict(score=score)
        start = dict(manifest_sha256="hash", seed=0)
        master = dict(self.flight(start), touch={}, onsets={}, forces=dict(samples=100), tau=[[1, 2, 3, 4]])
        mission = dict(on=[dict(event="ball_hits", zone="square", speed=5., mass=.43)])
        ball, _ = cr.ball_contacts(score, master["touch"], master["onsets"], mission)
        with tempfile.TemporaryDirectory() as d:
            proof = Path(d)
            impact = proof/"impact.json"
            impact.write_text(json.dumps(dict(obstacles=[], contacts=[], start_s=0., samples=100,
                                              event_s=431.8, recording_sha256="source", metrics_sha256="n",
                                              observer_sha256=cr.campus_balance.OBSERVER)))
            ref = proof / "manifest.json"
            ref.write_text(json.dumps(dict(starts=dict(test=start), mission=mission)))
            first = dict(case="test", manifest_sha256="hash", reference_sha256=cr.sha(ref),
                         columns={k: cr.canonical(v) for k,v in master.items()}, verdict_sha256=cr.verdict(metrics),
                         ball_hits=ball, unintended_touches=[], unintended_refined=[], official_touches=0, actor_overlaps={},
                         ball_geometry=dict(cr.ball_geometry(master, ball), trace_sha256=cr.sha(impact)), issues=[], metrics_sha256="m", source_sha256="source",
                         original_sha256=None, replay_exact=None, recording_file=dict(inode=[1, 2], path="a"),
                         metrics_file=dict(inode=[1, 3], path="b"))
            second = dict(first, metrics_sha256="n", recording_file=dict(inode=[1, 4], path="c"),
                          metrics_file=dict(inode=[1, 5], path="d"), replay_exact=True,
                          original_sha256="source", differences=[])
            (proof / "original.json").write_text(json.dumps(first))
            (proof / "replay.json").write_text(json.dumps(second))
            self.assertEqual(cr.verified(proof, "source", "m", master, metrics)["ball_hits"], ball)
            trace = impact.read_bytes()
            impact.write_bytes(trace.replace(b'"n"', b'"m"'))
            with self.assertRaisesRegex(ValueError, "different replay"):
                cr.verified(proof, "source", "m", master, metrics)
            impact.write_bytes(trace)
            master["tau"][0][2] += .1
            with self.assertRaises(ValueError):
                cr.verified(proof, "source", "m", master, metrics)

    def test_ball(self):
        launch = dict(event="ball_hits", zone="square", speed=5., mass=.43)
        hit = dict(thing="ball0_0", t=432.54, part="capL", kind="loose")
        score = dict(touches=[hit], events=[dict(event="ball_hits", t=431.8, zone="square")])
        key = "capL / ball0_0"
        touch = {key: [432.54, 432.56, .01]}
        pulses = {key: [[432.54, 432.56, 20., .3]]}

        def strike():
            return cr.ball_contacts(score, touch, pulses, dict(on=[launch]))

        report, other = strike()
        self.assertTrue(report["verified"])
        self.assertFalse(other)
        self.assertEqual(score["touches"], [hit])
        extra = dict(thing="person1")
        score["touches"].append(extra)
        self.assertEqual(strike()[1], [extra])
        score["touches"].remove(extra)
        for t in (400., 432.24, 433.21):
            hit["t"] = t
            self.assertEqual(strike()[1], [hit])
        hit["t"] = 432.54
        pulses.clear()
        self.assertFalse(strike()[0]["verified"])
