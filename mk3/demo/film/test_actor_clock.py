"""Simulation-only tests for resampling the stage motion of autonomy/play.py."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import filmspec as fs
import steps


def sample():
    # 1.25 m/s north for 0.4 s, stopped with velocity bearing zero, then east.
    people, t = [], []
    for i in range(60):
        tick = (i * 25 + 2) // 3
        k = (tick + 9) // 10
        x, y = max(k - 30, 0) * .025, min(k, 20) * .025
        person = [x, y, .12, 1.571 if k <= 20 else 0., 0. if 20 < k <= 30 else 1.25]
        people.append([person, [4., 1., 0., 0., 0.]])
        t.append(tick * .002)
    return dict(t=t, hz=60, people=people, bodies={}, mast=[], way={},
                info=dict(who=["person", "car"], actor_clock="simworld-50Hz",
                          cut=dict(recording_s=[10., 11.])))


class ActorTests(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.TemporaryDirectory()
        self.addCleanup(self.home.cleanup)
        self.file = Path(self.home.name) / "round_people.json"
        self.r = sample()

    def load(self):
        self.file.write_text(json.dumps(self.r))
        return fs.load(self.file)

    def test_native_samples_preserved(self):
        r = self.load()
        self.assertEqual(self.r["people"], r["cylinders"])
        self.assertIn("car", r["offstage"])
        self.assertEqual(len(r["people"][0]), 1)
        self.assertEqual([x for x in steps.recording(r) if x[1] > x[2]], [])
        np.testing.assert_allclose(np.array(r["people"])[::6, 0, :3],
                                   np.array(self.r["people"])[::6, 0, :3], atol=1e-12)

    def test_missing_names_use_stage_order(self):
        del self.r["info"]["who"]
        self.r["info"]["mission"] = "daily_round"
        for row in self.r["people"]:
            row[:] = [row[0]] * 8 + [row[1]] * 3
        r = self.load()
        self.assertEqual(len(r["people"][0]), 8)
        self.assertEqual(set(r["offstage"]), {"car", "barrier", "ball"})

    def test_unmarked_legacy_data_is_not_changed(self):
        del self.r["info"]["actor_clock"]
        r = self.load()
        self.assertNotIn("cylinders", r)
        self.assertEqual({x[0] for x in steps.recording(r) if x[1] > x[2]},
                         {"step person0", "turn person0 (rad)"})

    def test_sudden_jump_fails_before_interpolation(self):
        for row in self.r["people"][12:]:
            row[0][0] += .025
        with self.assertRaisesRegex(ValueError, "cylinder updates"):
            self.load()
        self.r["people"][11][0][0] += .025
        with self.assertRaisesRegex(ValueError, "velocity residual"):
            self.load()

    def test_late_capture_preserves_pre_roll(self):
        expected = self.r["people"][0][0][:3]
        self.r["info"]["cut"]["previous_people"] = self.r["people"][0]
        self.r["people"][0] = self.r["people"][1]
        self.r["t"][0] = .002
        self.assertEqual(self.load()["people"][0][0][:3], expected)
        del self.r["info"]["cut"]["previous_people"]
        self.assertEqual(self.load()["people"][0][0][:3], self.r["people"][1][0][:3])

    def test_inconsistent_velocity_or_sample_time(self):
        for term in (3, 4):
            self.r = sample()
            self.r["people"][8][0][term] = 0.
            with self.assertRaisesRegex(ValueError, "velocity residual"):
                self.load()
        self.r = sample()
        self.r["t"][20] -= .002
        with self.assertRaisesRegex(ValueError, "timestamps"):
            self.load()

    def test_track_changes_invalidate_shot_receipts(self):
        self.load()
        s = dict(id="people", rec="round_people", scene="campus")
        sha = fs.sha
        def stamp(p):
            return "other" if Path(p).name == "actor_clock.py" else sha(p)
        with patch.object(fs, "REC", self.home.name):
            old = fs.inputs(s)
            with patch.object(fs, "sha", stamp):
                self.assertNotEqual(fs.inputs(s)["shot"], old["shot"])


if __name__ == "__main__":
    unittest.main()
