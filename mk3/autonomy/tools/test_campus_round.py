"""The camera picker uses route legs and retains the native actor phase."""
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

import numpy as np

import campus_round as cr
from campus_focus import mismatch


class Round(unittest.TestCase):
    def test_routes(self):
        plan = json.loads((Path(cr.F.HERE)/"film.json").read_bytes())
        shots = {s["id"]: s for s in plan["shots"] if s["rec"] == "round"}
        steps = [dict(step=i, t=30.*(i+1), place="", ok=True) for i in range(18)]
        for k, place in {6: "crossing_east", 7: "bookshop", 8: "stairs", 10: "library_desk", 17: "lane_west"}.items():
            steps[k]["place"] = place
        score = dict(steps=steps, mission="daily_round")
        xy = np.zeros((60*560, 2))
        for t, pos in ((8, [-5, -18]), (184, [-5, -18]), (205, [3., -18]), (218, [6., -10.]),
                       (227, [7., -4.]), (244, [7., 12.]), (305, [14., 0.]), (516, [16., 25.])):
            xy[t*60+2] = pos
        found, missing = cr.intervals(xy, 60, score, shots)
        self.assertEqual(set(found), set(shots))
        self.assertFalse(missing)
        self.assertGreater(found["zebra"]["cue"], 180.)
        for v in found.values():
            self.assertLess(v["start"], v["stop"])
            self.assertFalse(round(60*v["start"]) % 6)
            self.assertFalse(round(60*v["stop"]) % 6)
        steps[6]["ok"] = False
        _, missing = cr.intervals(xy, 60, score, shots)
        self.assertEqual(set(missing), {"zebra", "kerb_low"})

    def test_blocked_guide(self):
        rec = dict(info=dict(actors=["guide"]), hz=60, v=[0.]*60,
                   people=[[[0., 0., 0.]]]*60, bodies=dict(base=[0.]*420),
                   law="", masses={}, control={}, geoms=[])
        step = dict(place="bookshop", t=1., ok=False)
        score = dict(mission="follow_me", steps=[step, dict(step, place="lane")])
        report = dict(concerns=[])
        self.assertEqual(cr.guide_windows(rec, dict(score=score), report), [])
        self.assertEqual(report["concerns"], ["leg 2 failed before motion"])
        self.assertIsNone(report["legs"][1]["mean_ground_m_s"])
        score["steps"][1]["ok"] = True
        with self.assertRaises(ValueError):
            cr.guide_windows(rec, dict(score=score), report)

    def test_replay_bundle(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            proof = root/"proof"
            proof.mkdir()
            expected = {}
            impact = proof/"impact.json"
            impact.write_bytes(b"{}")
            geom = dict(trace_sha256=cr.digest(impact))
            for name in ("manifest", "original", "replay", "metrics"):
                path = (root if name == "metrics" else proof)/(name+".json")
                path.write_bytes(json.dumps(dict(name=name, ball_geometry=geom), indent=2).encode()+b"\n")
                expected[name+"_sha256"] = cr.digest(path)
            (root/"audit.json").write_text(json.dumps(dict(daily_proof=expected)))
            path = proof/"original.json"
            original = path.read_bytes()
            path.write_bytes(original.strip())
            with self.assertRaisesRegex(ValueError, "original changed"):
                cr.include_proof(root, proof)
            self.assertFalse((root/"manifest.json").exists())
            path.write_bytes(original)
            impact.write_bytes(b"{}\n")
            with self.assertRaisesRegex(ValueError, "impact trace"):
                cr.include_proof(root, proof)
            impact.write_bytes(b"{}")
            cr.include_proof(root, proof)
            for path in proof.iterdir():
                self.assertEqual((root/path.name).read_bytes(), path.read_bytes())

    def test_two_impact_observations(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            proof = root/"proof"
            proof.mkdir()
            expected = {}
            first, second = proof/"original_impact.json", proof/"impact.json"
            first.write_bytes(b'{"metrics_sha256":"a"}')
            second.write_bytes(b'{"metrics_sha256":"b"}')
            payload = dict(original_impact_sha256=cr.digest(first),
                           ball_geometry=dict(trace_sha256=cr.digest(second)))
            for name in ("manifest", "original", "replay", "metrics"):
                path = (root if name == "metrics" else proof)/(name+".json")
                path.write_bytes(json.dumps(payload).encode())
                expected[name+"_sha256"] = cr.digest(path)
            (root/"audit.json").write_text(json.dumps(dict(daily_proof=expected)))
            raw = first.read_bytes()
            first.write_bytes(second.read_bytes())
            with self.assertRaisesRegex(ValueError, "original impact trace"):
                cr.include_proof(root, proof)
            first.write_bytes(raw)
            cr.include_proof(root, proof)
            self.assertEqual((root/first.name).read_bytes(), raw)

    def test_different_sources(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            f = root/"test.py"
            f.write_bytes(b"pass")
            with zipfile.ZipFile(root/"source.zip", "w") as archive:
                archive.write(f, "test.py")
            f.write_bytes(b"raise")
            with self.assertRaisesRegex(ValueError, "source differs"):
                cr.sources(root/"source.zip", root)

    def test_mismatch(self):
        r = dict(control={"lowlevel.py": "a", "wbc.py": "b"}, law="L", masses={"m": [1.]})
        self.assertEqual(mismatch(r, r), [])
        changed = dict(r, control={"lowlevel.py": "a"}, law="M", masses={"m": [2.]})
        self.assertEqual(mismatch(r, changed), ["wbc.py", "tyre law", "body masses or inertia"])
