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
