"""Film inventory tests on simulation fixtures only. No Blender or hardware needed."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import preflight as P

FS = P.FS


class PlanTests(unittest.TestCase):
    def test_exact_coverage_for_the_selected_geometry(self):
        for shot, method in (({}, "meshes"), ({"explode": 0}, "exploded"),
                             ({"show": {"layout": True}}, "pairs"),
                             ({"show": {"build": []}}, "pairs")):
            shot["n"] = 240
            shot["camera"] = dict(shutter=.12)
            good = dict(steps=True, every=1, coverage=dict(method=method, frames=240))
            if method != "pairs":
                good["coverage"]["shutter"] = .12
                wrong = {**good, "coverage": dict(method=method, frames=240, shutter=.5)}
                self.assertIn("coverage", P.coverage(shot, wrong))
            self.assertIsNone(P.coverage(shot, good))
            for wrong in (dict(steps=False), dict(every=6), dict(coverage=None),
                          dict(coverage=dict(method=method, frames=239)),
                          dict(coverage=dict(method="unexpected", frames=240))):
                with self.subTest(method=method, wrong=wrong):
                    self.assertIn("coverage", P.coverage(shot, {**good, **wrong}))

    def test_motion_requires_measured_clearance_and_mesh_checks(self):
        self.assertIn("no motion proof", P.motion(None))
        self.assertIn("mesh", P.motion(dict(looks=0, air=[.006, 1.])))
        for air in (None, [], [0., 0.], [.01, -1.], [float("nan"), 1.], [float("inf"), .1]):
            with self.subTest(air=air):
                self.assertIn("arm clearance", P.motion(dict(looks=1, air=air)))
        raw = dict(looks=2, air=[.006, 0.], bad=[], samples=16)
        film = dict(raw, looks=3, air=[.007, .01])
        good = dict(raw, looks=5, checker=FS.sha(str(Path(__file__).with_name("joints.py"))),
                    timeline=FS.sha(FS.__file__), tracks={"source": raw, "film": film})
        self.assertIsNone(P.motion(good, 16))
        self.assertIn("checker", P.motion(dict(good, checker="earlier")))
        self.assertIn("checker", P.motion(dict(looks=1, air=[.006, 0.])))
        for altered in (dict(timeline="old"), dict(looks=2), dict(air=[.007, .01]), dict(bad=["omitted"])):
            self.assertIsNotNone(P.motion({**good, **altered}))
        for label in ("source", "film"):
            other = "source" if label == "film" else "film"
            self.assertIsNotNone(P.motion(dict(good, tracks={other: raw})))
            for altered in (dict(looks=0), dict(samples=15), dict(air=[0., .1]), dict(bad=["omitted"])):
                replacement = {**good["tracks"][label], **altered}
                self.assertIsNotNone(P.motion(dict(good, tracks={**good["tracks"], label: replacement})))
        for n in (None, True, 0, 1, 15, 17, 16.):
            self.assertIn("sample coverage", P.motion(dict(good, samples=n), 16))

    def test_selected_timeline_with_empty_live_folder(self):
        plan = FS.plan(Path(FS.HERE, "film.json"))
        shots = P.planned(plan, set(), {})
        ids = [s["id"] for s in shots]
        self.assertEqual(ids[:7], ["r_parts", "r_assembly", "r_drive", "r_arm", "r_pack", "r_clear", "r_section"])
        self.assertEqual(ids[7:11], ["home", "wide", "zebra", "kerb_low"])
        self.assertNotIn("kerb", ids)
        i = ids.index("rolling")
        self.assertEqual(ids[i-1:i+2], ["sense", "rolling", "ramp"])
        self.assertEqual(ids[-2:], ["lane", "end"])
        self.assertEqual(len(shots), 22)
        self.assertEqual(P.duration(shots, plan["fps"])["frames"], 3043)
        self.assertEqual(P.duration(shots, 24, {"getup", "stairs"}), dict(frames=2640, seconds=110., in_range=True))
        self.assertEqual(P.duration(shots, 24, {"getup", "stairs", "lane"})["seconds"], 104.)
        self.assertTrue(all(s["source"] == "missing" for s in shots))

    def test_specific_live_then_generic_then_archive(self):
        f = dict(fps=24, shots=[dict(id="desk", rec="trip", dur=1)])
        archive = {"round_desk": "old"}
        for live, expected in [({"round_desk", "trip_desk", "trip"}, "round_desk"),
                               ({"trip", "trip_desk"}, "trip_desk"), ({"trip"}, "trip"), (set(), "round_desk")]:
            row, = P.planned(f, live, archive)
            self.assertEqual(row["rec"], expected)
            self.assertEqual(row["source"], "live" if live else "archive")

    def test_fallback_only_when_primary_unavailable(self):
        f = dict(fps=24, shots=[dict(id="a", rec="first", dur=1), dict(id="b", rec="other", only_without="a", dur=2)])
        for live, expected in [(set(), "a"), ({"other"}, "b"), ({"other", "first"}, "a")]:
            self.assertEqual([s["id"] for s in P.planned(f, live, {})], [expected])

    def test_no_live_or_archive_extraction(self):
        with tempfile.TemporaryDirectory() as folder:
            tar = Path(folder, "old.tar.xz")
            legacy = json.dumps(dict(info={}, press={w: [0., 0., 0.] for w in ("wheelL", "wheelR")})).encode()
            with tarfile.open(tar, "w:xz") as stream:
                item = tarfile.TarInfo("unfold.json")
                item.size = len(legacy)
                stream.addfile(item, io.BytesIO(legacy))
            self.assertIn("100 Hz", P.archived(Path(folder))["unfold"])
            self.assertEqual(list(Path(folder).iterdir()), [tar])

    def test_controller_checked_without_freeze(self):
        good = dict(table={"base": [1.]}, masses={"base": [1.]})
        with patch.object(FS, "_released", side_effect=[good, dict(good, table={"base": [2.]})]):
            self.assertIn("mass table", P.controller("c6"))
        with patch.object(FS, "_released", return_value=good):
            self.assertIsNone(P.controller("c6"))

    def test_controller_checks_the_guided_inventory(self):
        from tools import guided
        snapshot = dict(table={}, masses={})
        with tempfile.TemporaryDirectory() as tmp, patch.object(FS, "RELEASED", tmp), \
                patch.object(FS, "_released", return_value=snapshot):
            root = Path(tmp, "rolling")
            for name in guided.files("rolling"):
                p = root / name
                p.parent.mkdir(parents=True, exist_ok=True)
                p.touch()
            self.assertFalse((root / "control/lowlevel.py").exists())
            self.assertIsNone(P.controller("rolling"))
            (root / "control/rolling_driver.py").unlink()
            (root / "control/lowlevel.py").touch()
            self.assertIn("missing controller", P.controller("rolling"))


class InventoryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.plan = self.folder / "plan.json"
        s = dict(id="home", rec="unfold", scene="studio", dur=80, camera={})
        self.plan.write_text(json.dumps(dict(fps=24, shots=[s])))
        self.enterContext(patch.multiple(FS, REC=tmp.name, OUT=tmp.name, ROBOT=tmp.name,
                                         FROZEN=str(self.folder / "freeze.json"), WORKSHOP=str(self.folder / "studio.blend")))
        self.enterContext(patch.object(P, "archived", return_value={"unfold": "stale loads"}))
        self.enterContext(patch.object(P, "controller", return_value="stale controller"))
        self.enterContext(patch.dict(P.os.environ, FILM=str(self.plan)))

    def run_report(self, status):
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertEqual(P.main(), status)
        return json.loads(output.getvalue())

    def test_blocked_is_nonzero_and_creates_nothing(self):
        report = self.run_report(1)
        self.assertEqual(report["status"], "blocked")
        self.assertEqual(report["shots"][0]["source"], "archive")
        self.assertIn("stale controller", report["blockers"])
        self.assertIn("no motion proof in joints.json", report["blockers"])
        self.assertTrue(any("not frozen" in issue for issue in report["blockers"]))
        self.assertEqual(list(self.folder.iterdir()), [self.plan])

    def test_live_stale_loads_even_when_cad_unavailable(self):
        (self.folder / "unfold.json").write_text(json.dumps(dict(info={}, hz=1, t=[0.], people=[[]])))
        report = self.run_report(1)
        self.assertEqual(report["shots"][0]["source"], "live")
        self.assertIn("missing loads on the main wheels (record.py)", report["blockers"])
        self.assertIn("shot runs beyond recorded samples", report["blockers"])

    def test_campus_actor_distance_checked_before_freeze(self):
        film = json.loads(self.plan.read_text())
        film["shots"][0]["scene"] = "campus"
        self.plan.write_text(json.dumps(film))
        (self.folder / "unfold.json").write_text(json.dumps(dict(info={}, hz=1, t=[0.], people=[[]])))
        with patch.object(FS, "nearest", return_value=(2.134, 52)):
            report = self.run_report(1)
            self.assertEqual(report["blockers"]["person 2.134 m from camera in frame 52, minimum 6 m"], ["home"])
        with patch.object(FS, "nearest", return_value=(FS.NEAR, 52)):
            self.assertFalse(any("from camera" in reason for reason in self.run_report(1)["blockers"]))

    def test_unreadable_live_data_is_incomplete(self):
        (self.folder / "unfold.json").write_text("{")
        report = self.run_report(3)
        self.assertEqual(report["status"], "incomplete")
        self.assertTrue(any("JSONDecodeError" in error for error in report["errors"]))


if __name__ == "__main__":
    unittest.main()
