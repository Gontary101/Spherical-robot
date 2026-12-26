"""Synthetic simulation checks only. Run python mk3/demo/film/test_loads.py (no physical measurements)."""
import json
import math
from pathlib import Path
import runpy
import tempfile
import os
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import filmspec as FS
sys.path.insert(0, os.path.dirname(FS.HERE))
from record import FilmLoads


class FilmLoadTests(unittest.TestCase):
    def setUp(self):
        self.loads = FilmLoads()
        self.r = dict(info={}, t=[.002], forces=self.loads.result, press={w: [0., 0., 0.] for w in ("wheelL", "wheelR")})
        self.step()

    def step(self, arm=0, xyz=(0., 0., 0.), torque=0., edge=0., inner=False):
        # A single 2 ms pulse giving xyz after the 100 Hz filter, starting from rest.
        a = 1 - math.exp(-2 * math.pi * 100 * .002)
        forces = np.zeros((4, 3))
        forces[arm] = np.asarray(xyz) / a
        if inner: forces[arm + 2] = forces[arm]
        self.loads.step(.002, forces, np.array([torque, torque]), np.array([edge / a, 0.]), np.zeros(2))

    def test_incomplete_freeze(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "freeze.json")
            with open(path, "w") as stream:
                json.dump(dict(commit="abcdef0", steps={"build": {"result": "passed"}},
                               verdict="NOT FROZEN: inputs changed"), stream)
            with patch.object(FS, "FROZEN", path):
                self.assertIn("NOT FROZEN", FS.frozen())

    def test_controller_before_first_recording(self):
        with patch.object(FS.os.path, "exists", return_value=False):
            shots = FS.plan(os.path.join(FS.HERE, "film.json"))["shots"]
        controls = {s["rec"]: s["controller"] for s in shots}
        self.assertEqual(controls["getup"], "getup")
        self.assertEqual(controls["unfold"], "c6_guided")
        self.assertEqual(controls["rolling"], "rolling")
        self.assertEqual(controls["round"], "daily_guided")
        for name in ("stairs", "push", "ramp"):
            self.assertEqual(controls[name], "c6_guided")

    def test_historical_exterior_release_does_not_replace_freeze(self):
        s = dict(id="home", scene="studio", controller="c6", rec="unfold")
        historical = json.loads(Path(FS.HERE, "release.json").read_text())
        self.assertIn(s["id"], historical["shots"])
        with tempfile.TemporaryDirectory() as folder, patch.object(FS, "REC", folder), \
                patch.object(FS, "FROZEN", os.path.join(folder, "freeze.json")), \
                patch.object(FS, "sha", return_value=historical["robot"][:16]):
            self.assertIn("not frozen", FS.fit(s))
            self.assertIn("not frozen", FS.fit(dict(s, show={"layout": True})))

    def test_freeze_is_bound_to_inputs_steps_and_mesh(self):
        freeze = runpy.run_path(os.path.join(FS.MK3, "cad", "freeze.py"))
        with tempfile.TemporaryDirectory() as folder, patch.object(FS, "ROBOT", folder), \
                patch.object(FS, "FROZEN", os.path.join(folder, "freeze.json")):
            mesh = Path(folder, "robot.glb")
            mesh.write_bytes(b"fixture")
            steps = {"build", *(step[0] for step in freeze["STEPS"])}
            report = dict(commit="abcdef0", verdict="FROZEN: commit abcdef0", missing=[],
                          steps={name: {"result": "passed"} for name in steps},
                          margins=[[1., 1., 1., "calc arm", "LC5", "part", "stress"]],
                          files={"mk3/out/robot.glb": freeze["checksum"](mesh)[:16]},
                          inputs=freeze["inputs"](os.path.dirname(FS.MK3)))
            def check(**changes):
                Path(FS.FROZEN).write_text(json.dumps(report | changes))
                return FS.frozen()
            self.assertIsNone(check())
            self.assertIn("step list", check(steps={"build": {"result": "passed"}}))
            self.assertIn("inputs", check(inputs={}))
            self.assertIn("inputs", check(inputs=report["inputs"] | {"mk3/sim/model.py": "older"}))
            mesh.write_bytes(b"different CAD")
            self.assertIn("robot.glb", check())

    def test_replacing_take_invalidates_cached_loads_and_checksum(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(FS, "REC", folder), patch.object(FS, "_recs", {}):
            path = Path(folder, "unfold.json")
            self.r.update(hz=60, people=[[]])
            path.write_text(json.dumps(self.r))
            previous = FS.sha(str(path))
            self.assertIsNone(FS.load_limits(FS.rec("unfold")))
            # New file presented under the same name with identical size and mtime.
            fresh = path.with_suffix(".new")
            self.r["forces"]["samples"] = 0
            fresh.write_text(json.dumps(self.r))
            self.assertEqual(fresh.stat().st_size, path.stat().st_size)
            os.utime(fresh, ns=(path.stat().st_atime_ns, path.stat().st_mtime_ns))
            fresh.replace(path)
            self.assertNotEqual(previous, FS.sha(str(path)))
            self.assertIn("integration samples", FS.load_limits(FS.rec("unfold")))

    def test_freeze_cannot_replace_measurement(self):
        s = dict(id="home", scene="studio", controller="c6", rec="unfold")
        known = dict(table={"base": [1.]}, law="current", control={"lowlevel.py": "same"}, masses={"base": [1.]})
        self.r.update(known, way={"base": [1.]}, scrapes={}, touch={})
        with patch.object(FS, "rec", return_value=self.r), patch.object(FS, "frozen", return_value=None), \
                patch.object(FS, "_released", return_value=known), patch.object(FS, "hasty", return_value=None):
            self.assertIsNone(FS.fit(s))
            for wrong in ({"base": [True]}, {"base": None}, {"base": [1.01]}, {"base": [1.], "extra": [1.]}):
                with patch.dict(self.r, masses=wrong):
                    self.assertIn("mass", FS.fit(s))
            with patch.object(FS, "_released", side_effect=[known, dict(table={"base": [2.]})]):
                self.assertIn("different mass table", FS.fit(s))
            with patch.object(FS, "_released", side_effect=[known, dict(known, masses={"base": [2.]})]):
                self.assertIn("different body masses", FS.fit(s))
            with patch.dict(self.r["info"], assumed_recovery_clearance=True):
                self.assertIn("open space", FS.fit(s))
            with patch.dict(self.r["info"], candidate_mass_file="diagnostic"):
                self.assertIn("diagnostic", FS.fit(s))
            self.r["info"]["loads"] = dict(beyond=["body"])
            self.assertIn("body", FS.fit(s))
            self.r["info"].update(loads=dict(beyond=[]), compiled_loads=dict(never=.1))
            del self.r["forces"]
            self.assertIn("100 Hz", FS.fit(s))
            self.assertIsNone(FS.fit(dict(s, show={"layout": True})))

    def test_short_blow_missed_at_15_hz(self):
        for arm, limit, key in [(0, 600, "alongF100"), (1, 570, "alongR100")]:
            with self.subTest(arm=arm):
                self.setUp()
                self.step(arm, (-(limit + .01), 0., 0.))
                self.assertLess(self.r["forces"]["peaks"][("front15", "rear15")[arm]], 383)
                self.assertIn(key, FS.load_limits(self.r))

    def test_motor_torque_at_impact(self):
        self.step(xyz=(0., 0., 421.), torque=60.)
        self.assertIsNone(FS.load_limits(self.r))
        self.step(xyz=(0., 0., 421.), torque=-60.01)
        self.assertIn("hard100", FS.load_limits(self.r))

    def test_inner_wheel_combined_load_and_repeated_blow(self):
        self.step(xyz=(330., 115., 0.), inner=True)
        self.assertEqual(self.r["forces"]["over"]["blow"], 1)
        self.assertIsNone(FS.load_limits(self.r))
        for _ in range(10): self.step()
        self.step(xyz=(0., 251., 0.))
        self.assertIn("blow", FS.load_limits(self.r))

    def test_wheel_and_edge(self):
        self.loads.step(.002, np.zeros((4, 3)), np.zeros(2), np.zeros(2), np.array([0., 2180.]))
        self.r["press"]["wheelR"] = [.004, 2180., 3100.]
        self.assertIsNone(FS.load_limits(self.r))
        self.r["press"]["wheelR"][1] += .01
        self.assertIn("wheelR", FS.load_limits(self.r))
        self.r["press"]["wheelR"][1] = 2180.
        self.step(edge=821.)
        self.assertIn("edge100", FS.load_limits(self.r))

    def test_two_distinct_impacts_on_one_wheel(self):
        for load in (1441., 1300., 1441., 1100., 1441.):
            self.loads.step(.002, np.zeros((4, 3)), np.zeros(2), np.zeros(2), np.array([0., load]))
        self.assertIn("wheel", FS.load_limits(self.r))
        self.assertEqual([(e["part"], e["recording_s"]) for e in self.loads.result["events"]],
                         [("wheelR", .004), ("wheelR", .012)])

    def test_load_before_cut_still_counts(self):
        self.r["press"]["wheelR"] = [-11.028, 848., 859.]
        self.assertIsNone(FS.load_limits(self.r))
        self.r["press"]["wheelR"][1] = 2181.
        self.assertIn("wheelR", FS.load_limits(self.r))

    def test_incomplete_coverage(self):
        self.r["t"].append(.004)
        self.assertIn("do not cover", FS.load_limits(self.r))
        self.step()
        self.assertIsNone(FS.load_limits(self.r))

    def test_inconsistent_events(self):
        self.step(edge=610.)
        self.assertIsNone(FS.load_limits(self.r))
        event = self.loads.result["events"][0]
        for bad in (dict(part="armF"), dict(kind="wheel"), dict(ratio=float("nan")), dict(ratio=2.), dict(recording_s=.5)):
            with self.subTest(bad=bad), patch.dict(event, bad):
                self.assertIn("event", FS.load_limits(self.r))
        with patch.dict(self.loads.result, events=[]):
            self.assertIn("count", FS.load_limits(self.r))
            self.loads.result["over"]["edge"] = 0
            self.assertIn("peak", FS.load_limits(self.r))

    def test_wheel_peaks_need_matching_events(self):
        self.r["press"]["wheelL"] = [.002, 1441., 1500.]
        self.assertIn("peak", FS.load_limits(self.r))
        self.r["press"]["wheelL"] = [.002, 1440., 1439.]
        self.assertIn("raw peak", FS.load_limits(self.r))

    def test_bad_evidence(self):
        del self.r["press"]["wheelL"]
        self.assertIsNotNone(FS.load_limits(self.r))
        self.r["press"]["wheelL"] = [1., 0., 0.]
        for bad in (None, float("nan"), -1., True):
            self.r["forces"]["peaks"]["alongR100"] = bad
            self.assertIsNotNone(FS.load_limits(self.r))


if __name__ == "__main__":
    unittest.main()
