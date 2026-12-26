"""Reproduce the exact controller revisions and isolate benchmark imports."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent))
from stair_crest.travel import build_travel as travel
from stair_crest.travel import report


class TravelBench(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_revision_and_inputs(self):
        for version in travel.STAGES:
            with self.subTest(version=version):
                path = travel.build(self.root / f"rev{version}", version)
                self.assertEqual(travel.verify(path, version), path)
                other = 27 if version != 27 else 28
                with self.assertRaisesRegex(ValueError, "ctlb.py"):
                    travel.verify(path, other)
                with self.assertRaises(FileExistsError):
                    travel.build(path, version)
        with self.assertRaisesRegex(ValueError, "unknown"):
            travel.build(self.root / "invalid", 0)

    def test_report_coverage(self):
        jobs = [["history", 33001, []], ["guided", 33001, []]]
        row = dict.fromkeys(report.LIMITS, 0)
        row.update(
            seed=33001,
            opt=[],
            steps=0,
            reason=12,
            dual=0,
            issues=[],
            audit=dict.fromkeys(report.MARGINS, 1),
        )
        refusal = json.dumps(row | {"label": "guided"})
        fall = json.dumps(
            row
            | {
                "label": "history",
                "steps": 6,
                "reason": 1,
                "tries": 1,
                "miss_mm": 1,
                "edge": 620,
                "issues": ["edge"],
            }
        )
        data = refusal + "\n" + fall
        result = report.summarize(report.checked(data, jobs))
        self.assertEqual(
            (result["refused"], result["started"], result["arrived"]), (1, 1, 0)
        )
        self.assertEqual(result["falls"], ["history/33001"])
        self.assertEqual(result["problems"][0]["issues"], ["edge"])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            report.checked(data + "\n" + fall, jobs)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            report.checked(refusal, jobs)
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            report.checked(data.replace('["edge"]', "[]"), jobs)
        self.assertEqual(len(report.checked(refusal, jobs, partial=True)), 1)

    def _run_checks(self, revision, extra=()):
        dest = travel.build(self.root / "candidate", revision=revision)
        env = dict(
            os.environ,
            NUMBA_DISABLE_JIT="1",
            TREAD="best",
            N="7",
            OPENBLAS_NUM_THREADS="1",
        )
        env.pop("GYRA_MK3_MASSES", None)
        for script in ("_travel.py", "_transfer.py", *extra):
            subprocess.run(
                [sys.executable, "-I", "-B", str(HERE / script)],
                cwd=dest,
                env=env,
                check=True,
            )
        return dest

    def test_optional_reserve(self):
        self._run_checks(31, ("_reserve.py",))

    def test_optional_braking(self):
        self._run_checks(32, ("_reserve.py", "_braking.py"))

    def test_optional_window(self):
        self._run_checks(33, ("_reserve.py", "_braking.py", "_windowed.py"))

    def test_optional_reach(self):
        self._run_checks(
            34, ("_reserve.py", "_braking.py", "_windowed.py", "_headroom.py")
        )

    def test_optional_distance(self):
        self._run_checks(
            35,
            (
                "_reserve.py",
                "_braking.py",
                "_windowed.py",
                "_headroom.py",
                "_braked.py",
            ),
        )

    def test_meter_and_controller(self):
        dest = self._run_checks(travel.DEFAULT)
        for name in ("cl.py", "worker.py", "meter.py", "jobs.json", "roll.py"):
            path = dest / name
            original = path.read_bytes()
            path.write_bytes(original + b"\n")
            with self.assertRaisesRegex(ValueError, "changed"):
                travel.verify(dest)
            path.write_bytes(original)


if __name__ == "__main__":
    unittest.main()
