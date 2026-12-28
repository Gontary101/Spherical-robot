"""Known-answer mission audit data. No mission is run here."""
import json
from pathlib import Path
import tempfile
import unittest

import campus_extract
import campus_report
from test_cutrec import recording


def synthetic():
    r = recording()
    score = dict(mission="daily_round", physics="full", seconds=.2, passed=True, finished=True,
                 steps=[dict(step=i, ok=True) for i in range(20)], touches=[], ways_mm={}, falls=0,
                 loads=dict(beyond=[]), recorded_load_error=None, follow=None)
    info = dict(mission=score["mission"], seed=0, manifest_sha256="hash", until=1700.,
                recording=False, identity=None, cpu="test", model="test", geometry="test",
                mass_sha256="test", loads=score["loads"],
                substep_air=dict(chord_bound_m=.5, per_person={"actor": .5}, samples=101))
    r["forces"]["samples"] = 100
    return dict(info=info, score=score, concerns=[], forces=r["forces"], press=r["press"], touch={}, scrapes={})


class Report(unittest.TestCase):
    def test_independent_depth_draw(self):
        r = synthetic()
        event = dict(event="diagnostic depth cameras", t=0., glass_seed=2, sun=None,
                     scale=[1.0132817779250538, 1.0049426543179285], dropout=.14271313453136988)
        log = [event, dict(event="guide departure", t=0.), dict(event="guide detour", t=0.),
               dict(event="visible bend", t=0.)]
        r["info"].update(mission="follow_me", until=230., skate_speed=None, options=log,
                         identity=dict(scans=2, fresh=2, stale=0, wrong=0, ambiguous=0,
                                       smooth_scans=0, exceptions=[], arrival_age_s=[0.]*4))
        r["score"].update(mission="follow_me", events=list(log), follow=dict(longest_wrong_s=0.),
                          steps=r["score"]["steps"][:4])

        def concerns(seed, bend=True):
            return campus_report.row(r, "hash", "follow_me", 0, depth_seed=seed,
                                     guide_departure=True, visible_bend=bend, guide_detour=True)["concerns"]

        self.assertEqual(concerns(2), [])
        self.assertIn("guide detour requires visible bend", concerns(2, False))
        self.assertIn("depth camera scenario", concerns(1))
        self.assertIn("depth camera scenario", concerns(None))
        r["score"]["events"][0] = dict(event, dropout=.0)
        self.assertIn("depth camera scenario", concerns(2))

    def test_roller_approach_and_traffic_counters(self):
        r = synthetic()
        log = [dict(event="guide skate proposals", t=0., m_s=.25),
               dict(event="lane passing", t=0., proposals=0),
               dict(event="lane clearance", t=0., holds=0, steers=0),
               dict(event="turnaround queue", t=0., holds=0),
               dict(event="overtaking patience", t=0., holds=0),
               dict(event="guide alternate side", t=0., holds=0, steers=0),
               dict(event="guide roller approach", t=0., checks=0, lift_samples=0)]
        r["info"].update(mission="follow_me", until=230., skate_speed=.25, options=log,
                         identity=dict(scans=2, fresh=2, stale=0, wrong=0, ambiguous=0,
                                       smooth_scans=0, exceptions=[], arrival_age_s=[0.]*4))
        end = [event.copy() for event in log]
        end[2].update(holds=3, steers=1)
        for event in end[3:6]:
            event.update(holds=1)
        end[5].update(steers=1)
        end[6].update(checks=20, lift_samples=1)
        r["score"].update(mission="follow_me", events=end, follow=dict(longest_wrong_s=0.),
                          steps=r["score"]["steps"][:4])

        def audit(traffic=True, approach=True):
            return campus_report.row(r, "hash", "follow_me", 0, lane_clearance=True,
                                     lane_queue=True, lane_pass=True, guide_skate=True,
                                     guide_traffic=traffic, guide_approach=approach)["concerns"]

        self.assertEqual(audit(), [])
        self.assertIn("guide traffic", audit(traffic=False))
        self.assertIn("guide roller approach", audit(approach=False))
        end[6].update(lift_samples=21)
        self.assertIn("guide roller approach", audit())
        end[6].update(lift_samples=1)
        end[4].update(holds=2)
        self.assertIn("guide traffic", audit())
        end[4].update(holds=1)
        end[5].update(steers=2)
        self.assertIn("guide traffic", audit())
        end[5].update(steers=1)
        log[4].update(holds=1)
        self.assertIn("guide traffic", audit())

    def test_lane_scenario_options(self):
        r = synthetic()
        r["info"]["options"] = [dict(event="lane clearance", t=0.)]
        missing = campus_report.row(r, "hash", "daily_round", 0, lane_clearance=True)
        self.assertIn("lane clearance scenario", missing["concerns"])
        r["score"]["events"] = [dict(event="lane clearance", t=0., steers=1, holds=0)]
        valid = campus_report.row(r, "hash", "daily_round", 0, lane_clearance=True)
        self.assertEqual(valid["concerns"], [])

    def test_guide_skate(self):
        r = synthetic()
        log = [dict(event="guide skate proposals", t=0., m_s=.25)]
        r["info"].update(mission="follow_me", until=230., skate_speed=.25, options=log,
                         identity=dict(scans=2, fresh=2, stale=0, wrong=0, ambiguous=0,
                                       smooth_scans=0, exceptions=[], arrival_age_s=[0.]*4))
        r["score"].update(mission="follow_me", events=log, follow=dict(longest_wrong_s=0.),
                          steps=r["score"]["steps"][:4])
        valid = campus_report.row(r, "hash", "follow_me", 0, guide_skate=True)
        self.assertFalse(valid["concerns"])
        log.extend([dict(event="merge guard enabled", t=0.), dict(event="turn landing", t=0.)])
        opts = dict(guide_skate=True, guard_merge=True, turn_landing=True)
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        invalid = campus_report.row(r, "hash", "follow_me", 0, guide_skate=True)
        self.assertEqual(invalid["concerns"], ["merge guard enabled", "turn landing"])
        log.append(dict(event="shadow search", t=0.))
        self.assertIn("shadow search", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, shadow_search=True, **opts)["concerns"])
        log.append(dict(event="hold merged pair", t=0.))
        opts.update(shadow_search=True, hold_merge=True)
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        log.append(dict(event="protect sightline", t=0.))
        self.assertIn("protect sightline", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["protect_sightline"] = True
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        log.append(dict(event="yield progress", t=0.))
        self.assertIn("yield progress", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["yield_progress"] = True
        log.append(dict(event="front crossing", t=0., resets_s=[]))
        self.assertIn("front crossing", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["yield_front"] = True
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        r["score"]["events"] = log[:-1] + [dict(log[-1], resets_s=[.1])]
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        for bad in ([.1, .1], [.2], [.01], [.1, 0.], [True], None):
            r["score"]["events"][-1]["resets_s"] = bad
            self.assertIn("front crossing", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        r["score"]["events"] = log
        log.pop()
        opts.pop("yield_front")
        log.extend([dict(event="lane clearance", t=0., holds=0), dict(event="turnaround queue", t=0., holds=0)])
        def audit_queue():
            return campus_report.row(r, "hash", "follow_me", 0, lane_queue=True, lane_clearance=True, **opts)["concerns"]

        self.assertFalse(audit_queue())
        log[-1]["holds"] = 1
        self.assertIn("turnaround queue", audit_queue())
        del log[-2:]
        log.append(dict(event="visible bend", t=0.))
        self.assertIn("visible bend", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["visible_bend"] = True
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["guide_stride"] = True
        log.append(dict(event="guide stride", t=0., pauses=0, held=0))
        self.assertFalse(campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        log.extend([dict(event="lane clearance", t=0.), dict(event="lane passing", t=0., proposals=0)])
        valid = campus_report.row(r, "hash", "follow_me", 0, lane_clearance=True, lane_pass=True, **opts)
        self.assertFalse(valid["concerns"])
        invalid = campus_report.row(r, "hash", "follow_me", 0, lane_pass=True, **opts)
        self.assertIn("lane passing", invalid["concerns"])
        log[-1]["proposals"] = 1
        invalid = campus_report.row(r, "hash", "follow_me", 0, lane_clearance=True, lane_pass=True, **opts)
        self.assertIn("lane passing", invalid["concerns"])
        del log[-2:]
        log[-1]["held"] = 1
        self.assertIn("guide stride", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        opts["guard_merge"] = False
        self.assertIn("hold requires merge guard", campus_report.row(r, "hash", "follow_me", 0, **opts)["concerns"])
        del log[1:]
        r["info"]["skate_speed"] = None
        invalid = campus_report.row(r, "hash", "follow_me", 0, guide_skate=True)
        self.assertEqual(invalid["concerns"], ["guide skate proposal bound"])

    def test_reverse_support_evidence(self):
        r = synthetic()
        log = dict(event="reverse support", t=0., checks=0, veto_samples=0)
        r["info"]["options"] = [log]
        r["score"]["events"] = [dict(log, checks=600, veto_samples=25)]
        def concerns():
            return campus_report.row(r, "hash", "daily_round", 0, reverse_support=True)["concerns"]
        self.assertFalse(concerns())
        self.assertIn("reverse support", campus_report.row(r, "hash", "daily_round", 0)["concerns"])
        for invalid in [dict(t=.01), dict(checks=0), dict(checks=24), dict(veto_samples=-1)]:
            r["score"]["events"] = [dict(dict(log, checks=600, veto_samples=25), **invalid)]
            self.assertIn("reverse support", concerns())

    def test_paved_support_evidence(self):
        r = synthetic()
        log = dict(event="reverse support", t=0., checks=0, veto_samples=0, paved_vetoes=0)
        r["info"]["options"] = [log]
        event = dict(log, checks=600, veto_samples=25, paved_vetoes=32)
        r["score"]["events"] = [event]

        def concerns(active=True, reverse=True):
            return campus_report.row(r, "hash", "daily_round", 0, reverse_support=reverse, paved_support=active)["concerns"]

        self.assertFalse(concerns())
        self.assertIn("paved support", concerns(active=False))
        self.assertIn("paved support", concerns(reverse=False))
        for value in (None, True, 2.5, -1, 601):
            r["score"]["events"] = [dict(event, paved_vetoes=value)]
            self.assertIn("paved support", concerns())
        del event["paved_vetoes"]
        r["score"]["events"] = [event]
        self.assertIn("paved support", concerns())

    def test_barrier_clearance_evidence(self):
        r = synthetic()
        log = dict(event="barrier clearance", t=0., standoff_m=.05, stride_m=.35, delays=0, holds=0)
        lane = dict(event="lane clearance", t=0., holds=0, steers=0)
        r["info"]["options"] = [log, lane]
        event = dict(log, holds=6, delays=3)
        r["score"]["events"] = [event, dict(lane, holds=9), dict(event="way_blocked"), dict(event="way free again")]

        def concerns(active=True):
            return campus_report.row(r, "hash", "daily_round", 0, barrier_clearance=active, lane_clearance=True)["concerns"]

        self.assertFalse(concerns())
        self.assertIn("barrier clearance", concerns(active=False))
        for value in (None, True, 2.5, -1, 10):
            r["score"]["events"][0] = dict(event, holds=value)
            self.assertIn("barrier clearance", concerns())
        r["score"]["events"][0] = event
        r["score"]["events"].pop()
        self.assertIn("market closure absent, repeated or unreleased", concerns())

    def test_lane_yield_evidence(self):
        r = synthetic()
        log = dict(event="lane yielding", t=0., holds=0, steers=0)
        lane = dict(event="lane clearance", t=0., holds=0, steers=0)
        r["info"]["options"] = [log, lane]
        event = dict(log, holds=6, steers=3)
        r["score"]["events"] = [event, dict(lane, holds=9, steers=4)]

        def concerns(active=True, clearance=True):
            return campus_report.row(r, "hash", "daily_round", 0, lane_yield=active, lane_clearance=clearance)["concerns"]

        self.assertFalse(concerns())
        self.assertIn("lane yielding", concerns(active=False))
        self.assertIn("lane yielding", concerns(clearance=False))
        for value in (None, True, 2.5, -1, 5):
            r["score"]["events"][0] = dict(event, steers=value)
            self.assertIn("lane yielding", concerns())

    def test_roller_edge_evidence(self):
        r = synthetic()
        log = dict(event="roller edge", t=0., checks=0, lift_samples=0)
        r["info"]["options"] = [log]
        r["score"]["events"] = [dict(log, checks=600, lift_samples=25)]
        def concerns():
            return campus_report.row(r, "hash", "daily_round", 0, roller_edge=True)["concerns"]
        self.assertFalse(concerns())
        self.assertIn("roller edge", campus_report.row(r, "hash", "daily_round", 0)["concerns"])
        for invalid in [dict(t=.01), dict(checks=0), dict(checks=24), dict(lift_samples=-1)]:
            r["score"]["events"] = [dict(dict(log, checks=600, lift_samples=25), **invalid)]
            self.assertIn("roller edge", concerns())

    def test_round_scenario_options(self):
        r = synthetic()
        r["info"]["options"] = [dict(event="landing slide target", t=0., m_s=.4),
                                dict(event="ground ball clearance", t=0., margin_m=.10)]
        r["score"]["events"] = [dict(d) for d in r["info"]["options"]]
        opts = dict(slide_round=True, yield_ball=True)
        self.assertFalse(campus_report.row(r, "hash", "daily_round", 0, **opts)["concerns"])
        self.assertEqual(len(campus_report.row(r, "hash", "daily_round", 0)["concerns"]), 2)
        r["score"]["events"][0]["m_s"] = .6
        r["score"]["touches"] = [dict(thing="ball0_0")]
        issues = campus_report.row(r, "hash", "daily_round", 0, **opts)["concerns"]
        self.assertIn("round landing target", issues)
        self.assertIn("contact, actor overlap or fall", issues)

    def test_flight_case(self):
        r = synthetic()
        log = [dict(event="ground ball clearance", t=0., margin_m=.10),
               dict(event="flight clearance", t=0., margin_m=.10, geometry_margin_m=.02, delays=[])]
        r["info"]["options"] = log
        r["score"]["events"] = list(log)
        def concerns():
            return campus_report.row(r, "hash", "daily_round", 0, yield_ball=True, wait_throw=True)["concerns"]
        self.assertTrue(concerns())
        r["score"]["events"].append(dict(event="ball_hits", t=.1))
        self.assertFalse(concerns())
        r["score"]["events"].append(dict(event="ball_hits", t=.2))
        self.assertTrue(concerns())

    def test_missing_result_and_duplicate(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            entry = folder / "daily_round-0"
            entry.mkdir()
            (entry / "metrics.json").write_text(json.dumps(synthetic()))
            report = campus_report.panel(folder, "daily_round", [0, 1], "hash")
            self.assertEqual(report["screened"], 1)
            self.assertEqual(report["expected"], 2)
            self.assertIn("missing", report["rows"][1]["concerns"][0])
            with self.assertRaises(ValueError):
                campus_report.panel(folder, "daily_round", [0, 0], "hash")

    def test_official_and_independent_identity(self):
        r = synthetic()
        r["score"].update(mission="follow_me", steps=r["score"]["steps"][:4], follow=dict(longest_wrong_s=.1))
        r["info"].update(mission="follow_me", until=230., skate_speed=None,
                         identity=dict(scans=2, fresh=2, stale=0, wrong=0, ambiguous=0,
                                       smooth_scans=0, exceptions=[], arrival_age_s=[0.]*4))
        report = campus_report.row(r, "hash", "follow_me", 0)
        self.assertIn("missing or incorrect official guide tracking", report["concerns"])
        r["score"]["follow"]["longest_wrong_s"] = 0.
        r["info"]["options"] = [dict(event="guide passing")]
        report = campus_report.row(r, "hash", "follow_me", 0)
        self.assertIn("cooperative guide scenario", report["concerns"])
        r["score"]["events"] = [dict(event="guide passing", passes=[])]
        report = campus_report.row(r, "hash", "follow_me", 0, guide_pass=True)
        self.assertFalse(report["concerns"])
        r["info"]["identity"]["wrong"] = 1
        report = campus_report.row(r, "hash", "follow_me", 0)
        self.assertIn("identity, coverage or speed permission", report["concerns"])

    def test_contact_between_official_samples(self):
        r = synthetic()
        r["score"].update(refined_touches=[dict(thing="ball0_0")], contact_window_s=[0., .2],
                          score=dict(touches=0, refined_touches=1))
        issues = campus_report.row(r, "hash", "daily_round", 0)["concerns"]
        self.assertIn("contact, actor overlap or fall", issues)
        self.assertNotIn("accepted contact history", issues)
        r["score"]["score"]["refined_touches"] = 0
        self.assertIn("accepted contact history", campus_report.row(r, "hash", "daily_round", 0)["concerns"])

    def test_force_and_coverage(self):
        result = synthetic()
        result["forces"]["over"]["blow"] = 2
        result["info"]["substep_air"]["samples"] -= 1
        found = campus_report.row(result, "wrong", "daily_round", 0)
        self.assertIn("protocol", found["concerns"])
        self.assertIn("load history", found["concerns"])
        self.assertIn("pedestrian separation or coverage", found["concerns"])

    def test_legacy_rejection(self):
        r = recording()
        metrics = synthetic()
        metrics.pop("info")
        metrics.update(start=0., end=.2)
        r["t"][-1] = .2
        r["forces"] = metrics["forces"]
        r["scrapes"] = {}
        self.assertIn("legacy recording without package manifest", campus_extract.parent(r, metrics))
        r["press"] = {}
        with self.assertRaisesRegex(ValueError, "loads"):
            campus_extract.parent(r, metrics)


if __name__ == "__main__":
    unittest.main()
