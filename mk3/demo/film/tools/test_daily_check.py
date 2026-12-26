"""Small invalid-input checks for the daily-round source and replay gate."""
import copy
from pathlib import Path
import tempfile
import unittest

import filmspec as fs
from tools import daily_check as dc


class DailyChecks(unittest.TestCase):
    def test_only_round_shots_change_controller(self):
        plan = fs.plan(Path(fs.HERE) / "film.json")
        shots = {s["id"] for s in plan["shots"] if s["controller"] == dc.NAME}
        self.assertEqual(shots, set(dc.SHOTS))
        self.assertEqual(shots, {s["id"] for s in plan["shots"] if s["rec"] == "round"})

    def test_only_one_source_changed_in_common(self):
        root = Path(fs.RELEASED) / dc.NAME
        m = dc.read(root / "proof/manifest.json")
        self.assertEqual(dc.plant(root, m), m)
        dc.packages(m)
        broken = copy.deepcopy(m)
        next(iter(broken["packages"].values()))["files"]["mk3/control/wbc.py"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "different driver"):
            dc.packages(broken)
        with self.assertRaisesRegex(ValueError, "wrong WBC"):
            dc.plant(root, dict(m, control={**m["control"], "wbc.py": "cb1498e0a0d8"}))

    def test_reject_changed_mass_table(self):
        root = Path(fs.RELEASED) / dc.NAME
        m = dc.read(root / "proof/manifest.json")
        with self.assertRaisesRegex(ValueError, "table"):
            dc.plant(root, dict(m, table={}))

    def test_require_proof(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIn("manifest.json", dc.check(Path(tmp), compiled={}))

    def test_deterministic_verdict(self):
        a = dict(score=dict(ms=4, wall=99, seconds=17), start=0)
        b = dict(score=dict(ms=8, wall=57, seconds=17), start=0)
        self.assertEqual(dc.verdict(a), dc.verdict(b))
        b["score"]["seconds"] = 16
        self.assertNotEqual(dc.verdict(a), dc.verdict(b))

    def test_replay_must_cover_applied_torques(self):
        source = "a" * 64
        fields = ("source_sha256", "metrics_sha256", "verdict_sha256", "manifest_sha256")
        raw = dict.fromkeys(fields, source)
        raw.update(original_sha256=None, replay_exact=None, columns={})
        repeat = dict(raw, original_sha256=source, replay_exact=True)
        with self.assertRaisesRegex(ValueError, "fingerprints"):
            dc.replay(raw, repeat)

    def test_changed_applied_torques(self):
        source = "b" * 64
        row = dict.fromkeys(("source_sha256", "metrics_sha256", "verdict_sha256", "manifest_sha256",
                             "case", "reference_sha256"), source)
        row.update(original_sha256=None, replay_exact=None, frames=60, force_samples=500, official_touches=1,
                   ball_geometry={}, columns=dict.fromkeys(
                       ("tau", "t", "v", "w", "bodies", "way", "onsets", "touch", "forces", "press"), source))
        repeat = dict(row, original_sha256=source, replay_exact=True, differences=[], metrics_sha256="d" * 64,
                      columns=dict(row["columns"], tau="c" * 64))
        with self.assertRaisesRegex(ValueError, "columns"):
            dc.replay(row, repeat)

    @staticmethod
    def launch(hit=False):
        event = dict(event="ball_hits", zone="square", t=2.)
        touches = [dict(t=2.75, thing="ball0_0", kind="loose", part="capL")] if hit else []
        score = dict(mission="daily_round", physics="full", camera="final", finished=True, passed=True,
                     steps=[dict(ok=True)], falls=0, loads={"beyond": []}, recorded_load_error=None, seconds=4.,
                     ways_mm={}, touches=touches, events=[event], score=dict(touches=len(touches)))
        ball = dict(events=[event], touches=touches, mass_kg=.43, speed_m_s=5., verified=True, touch={}, onsets={},
                    refined_only=False)
        geom = dict(nearest={str(i): dict(distance_m=.06) for i in range(8)},
                    launch=dict(event_s=2., interval_s=[2.016, 2.034], velocity_m_s=[5., 0., 3.549],
                                translational_J=.215 * (25. + 3.549 ** 2), range_m=4., verified=True))
        if hit:
            geom.update(incoming_m_s=[4., 0., 0.], incoming_translational_J=3.44)
            ball["touch"]["capL / ball0_0"] = [2.75, 2.764, .001]
            ball["onsets"]["capL / ball0_0"] = [[2.75, 2.764, 12., .08]]
        report = dict(official_touches=len(touches), force_samples=2000, issues=[], actor_overlaps={},
                      unintended_touches=[], unintended_refined=[], ball_geometry=geom, ball_hits=ball)
        return score, report

    def test_measured_launch_with_or_without_contact(self):
        for hit in (False, True):
            dc.mission(*self.launch(hit))

    def test_refined_hit_requires_an_unsampled_penetration_interval(self):
        score, report = self.launch(True)
        score["score"]["touches"] = report["official_touches"] = 0
        score["touches"] = []
        ball = report["ball_hits"]
        ball.update(refined_only=True, touches=[])
        key = "capL / ball0_0"
        with self.assertRaisesRegex(ValueError, "100 Hz"):
            dc.mission(score, report)
        ball["touch"][key][:2] = ball["onsets"][key][0][:2] = [2.75125, 2.75975]
        dc.mission(score, report)
        self.assertEqual(report["official_touches"], 0)
        ball["refined_only"] = False
        with self.assertRaisesRegex(ValueError, "official counter"):
            dc.mission(score, report)

    def test_reject_second_physical_contact_even_if_unsampled(self):
        score, report = self.launch(True)
        report["unintended_refined"] = [dict(thing="person0")]
        with self.assertRaisesRegex(ValueError, "unplanned"):
            dc.mission(score, report)
        report["unintended_refined"] = []
        ball = report["ball_hits"]
        for field in ("touch", "onsets"):
            ball[field]["capR / ball0_0"] = ball[field]["capL / ball0_0"]
        with self.assertRaisesRegex(ValueError, "extra"):
            dc.mission(score, report)

    def test_contact_cannot_be_shifted_away_from_the_official_tick(self):
        score, report = self.launch(True)
        score["touches"][0]["t"] += .01
        with self.assertRaisesRegex(ValueError, "off-schedule"):
            dc.mission(score, report)

    def test_launch_requires_motion_even_without_contact(self):
        score, report = self.launch()
        report["ball_geometry"]["launch"]["velocity_m_s"] = [0., 0., 0.]
        with self.assertRaisesRegex(ValueError, "football motion"):
            dc.mission(score, report)

    def test_missed_ball_cannot_have_a_contact(self):
        score, report = self.launch()
        report["ball_hits"]["onsets"] = {"capL / ball0_0": [[2.75, 2.764, 12., .08]]}
        with self.assertRaisesRegex(ValueError, "unreported football impact"):
            dc.mission(score, report)

    def test_hit_requires_matching_force_history(self):
        score, report = self.launch(True)
        report["ball_hits"]["onsets"] = {}
        with self.assertRaisesRegex(ValueError, "force history"):
            dc.mission(score, report)

    def test_same_speed_does_not_prove_a_staged_throw(self):
        score, report = self.launch()
        report["ball_geometry"]["launch"]["range_m"] = .1
        with self.assertRaisesRegex(ValueError, "football motion"):
            dc.mission(score, report)

    def test_other_onsets_block_the_scene(self):
        score, report = self.launch(True)
        report["ball_hits"]["onsets"]["capL / ball0_0"].append([3.9, 3.95, 10., .01])
        with self.assertRaisesRegex(ValueError, "force history"):
            dc.mission(score, report)

    def test_miss_still_requires_pedestrian_clearance(self):
        score, report = self.launch()
        report["ball_geometry"]["nearest"]["0"]["distance_m"] = -.001
        with self.assertRaisesRegex(ValueError, "overlap"):
            dc.mission(score, report)

    def test_observer_must_belong_to_independent_replay_even_for_a_miss(self):
        _, report = self.launch(False)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "impact.json"
            path.write_text('{"recording_sha256":"a","metrics_sha256":"b"}')
            report["ball_geometry"]["trace_sha256"] = dc.sha(path)
            replay = dict(source_sha256="a", metrics_sha256="x")
            with self.assertRaisesRegex(ValueError, "different replay trace"):
                dc.impact(Path(tmp), report, replay, {})

    def test_pedestrian_minimum_belongs_to_the_measured_walkers(self):
        air = dict(samples=501, endpoint_m=.2, chord_bound_m=.18, per_person={"front": .18, "rear": .3},
                   bound_person="front")
        info = dict(actors=["front", "truck", "rear"], who=["person", "car", "person"], substep_air=air)
        score = dict(seconds=1.)
        geo = dict(nearest={"front": {}, "rear": {}})
        dc.clearance(info, score, geo)
        for changes in (dict(bound_person="rear"), dict(endpoint_m=0), dict(samples=500),
                        dict(per_person={"front": .18}), dict(per_person={"front": .18, "rear": -.1})):
            with self.subTest(changes), self.assertRaisesRegex(ValueError, "pedestrian"):
                dc.clearance(dict(info, substep_air=dict(air, **changes)), score, geo)
        with self.assertRaisesRegex(ValueError, "coverage"):
            dc.clearance(info, score, dict(nearest={"front": {}, "truck": {}}))

    def test_actor_overlap_and_accidental_hit_block_before_ball(self):
        score = dict(mission="daily_round", physics="full", camera="final", finished=True, passed=True,
                     steps=[dict(ok=True)], falls=0, loads={"beyond": []}, recorded_load_error=None,
                     ways_mm={"person1 / ball0": 221})
        with self.assertRaisesRegex(ValueError, "actors"):
            dc.mission(score, {})
        score["ways_mm"] = {}
        with self.assertRaisesRegex(ValueError, "unplanned"):
            dc.mission(score, dict(actor_overlaps={}, unintended_touches=[dict(thing="person1")]))


if __name__ == "__main__":
    unittest.main()
