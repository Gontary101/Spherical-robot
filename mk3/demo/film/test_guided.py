"""Guided release gates. Set GUIDED_ROLLING and GUIDED_GETUP to also test the prepared directories."""

import json
import os
import runpy
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import filmspec as fs

G = runpy.run_path(str(Path(fs.HERE) / "tools/guided.py"))


def shot(kind):
    return {"scene": "campus", "rec": kind, "controller": kind}


class Selection(unittest.TestCase):
    def test_existing_freeze_required(self):
        for kind in G["KINDS"]:
            with patch.object(fs, "frozen", return_value="no frozen CAD"):
                self.assertEqual(fs.fit(shot(kind)), "no frozen CAD")

    def test_wrong_kind_or_scene(self):
        with patch.object(fs, "frozen", return_value=None):
            for kind in G["KINDS"]:
                for bad in (
                    {"rec": "other"},
                    {"scene": "studio"},
                    {"driver": "other"},
                    {"explode": 1.0},
                ):
                    self.assertIn("guided controller", fs.fit(shot(kind) | bad))
                marker = (
                    "rolling_driver.py" if kind == "rolling" else "recovery_sensor.py"
                )
                with patch.object(
                    fs, "rec", return_value={"control": {marker: "dummy"}}
                ):
                    self.assertIn(
                        "requires its own", fs.fit(shot(kind) | {"controller": "c7"})
                    )

    def test_controller_sets(self):
        self.assertEqual(
            G["modules"]("rolling"),
            {"arms.py", "estimator.py", "free_roll.py", "wbc.py", "rolling_driver.py"},
        )
        self.assertIn("lowlevel.py", G["modules"]("getup"))

    def test_limits_on_repinning(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "model.py"
            p.write_text("MASS = {\n'body': 1\n}\nSENSOR = 1\n")
            expected = G["skeleton"](p)
            p.write_text("MASS = {'body': 2}\nSENSOR = 1\n")
            self.assertEqual(G["skeleton"](p), expected)
            p.write_text("MASS = {'body': 2}\nSENSOR = 2\n")
            self.assertNotEqual(G["skeleton"](p), expected)
            p.write_text("MASS = external_table()\n")
            with self.assertRaises(ValueError):
                G["skeleton"](p)


class Stages(unittest.TestCase):
    """The freeze fixture isolates the subsequent gates. No production flags or reports are changed."""

    def inspect_stage(self, kind, path):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "mk3"
            shutil.copytree(path, root)
            home = root / "autonomy/tools" / kind
            proof = home / "proof"
            rec = root / "demo/rec"
            with (
                patch.object(fs, "REC", str(rec)),
                patch.object(fs, "RELEASED", str(root / "autonomy/tools")),
                patch.object(fs, "_recs", {}),
            ):
                plan = (
                    Path(fs.MK3) / "bench/rolling/shot.json"
                    if kind == "rolling"
                    else Path(fs.HERE) / "film.json"
                )
                s = next(q for q in fs.film(plan)["shots"] if q["id"] == kind) | {
                    "controller": kind
                }
                with patch.object(fs, "frozen", return_value=None):
                    self.assertIsNone(fs.fit(s))
                    r = fs.rec(kind)
                    self.assertIsNotNone(fs.fit(s | {"claim": {"lean": [150, 180]}}))
                    with patch.dict(r["info"], assumed_recovery_clearance=True):
                        self.assertIn("open space", fs.fit(s))
                    with patch.dict(r["forces"], samples=0):
                        self.assertIn("integration samples", fs.fit(s))
                    for key in tuple(r["control"]):
                        with patch.dict(r["control"]):
                            del r["control"][key]
                            self.assertIsNotNone(fs.fit(s), key)
                    if kind == "rolling":
                        with patch.dict(r["info"]["source_sha256"]):
                            del r["info"]["source_sha256"]["sim/arm_shapes.json"]
                            self.assertIn("fingerprints", fs.fit(s))
                    else:
                        with patch.dict(r["info"]["survey"], manifest="other"):
                            self.assertIn("manifest", fs.fit(s))
                    for file in (
                        proof / "replay.json",
                        proof / G["RAW"][kind][0],
                        home / "control/arm_air.npz",
                    ):
                        backup = file.read_bytes()
                        file.write_bytes(b"{}")
                        self.assertIsNotNone(fs.fit(s), file.name)
                        file.write_bytes(backup)
                    report = proof / "audit.json"
                    raw = report.read_bytes()
                    altered = json.loads(raw)
                    if kind == "rolling":
                        altered["commands"]["count"] -= 1
                    else:
                        altered["recovery"]["max_command_error"] = 1e-10
                    report.write_text(json.dumps(altered))
                    self.assertIn("replay failed", fs.fit(s))
                    report.write_bytes(raw)
                    extra = home / "control/unrecorded.py"
                    extra.touch()
                    self.assertIn("file set", fs.fit(s))
                    extra.unlink()
                    self.assertIsNone(fs.fit(s))
                    # Same JSON data with different raw bytes must invalidate the receipt.
                    recorded = rec / f"{kind}.json"
                    recorded.write_bytes(recorded.read_bytes() + b"\n")
                    self.assertIn("proof invalid", fs.fit(s))

    @unittest.skipUnless(os.getenv("GUIDED_ROLLING"), "supply prepared rolling tree")
    def test_rolling(self):
        self.inspect_stage("rolling", os.environ["GUIDED_ROLLING"])

    @unittest.skipUnless(os.getenv("GUIDED_GETUP"), "supply prepared getup tree")
    def test_getup(self):
        self.inspect_stage("getup", os.environ["GUIDED_GETUP"])


if __name__ == "__main__":
    unittest.main()
