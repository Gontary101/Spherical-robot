"""Small tests including a real H.264 remux and a wrong-order, equal-length remux."""

import contextlib
import hashlib
import io
import json
import os
import subprocess as sp
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import pictureqa as qa


def synthetic(values, changing=False):
    return [
        qa.Sample(
            str(i if changing else v),
            np.full(120, v, dtype=np.float32),
            np.full(240, 128, dtype=np.float32),
            float(v <= 24),
            float(v >= 235),
        )
        for i, v in enumerate(values)
    ]


def events(values, changing=False):
    return {f["kind"]: f for f in qa.review(synthetic(values, changing), 100)["flags"]}


class Signals(unittest.TestCase):
    def test_runs(self):
        self.assertEqual(list(qa.runs(iter([]))), [])
        self.assertEqual(list(qa.runs(iter([1, 0, 1, 1, 0, 1]))), [(0, 0), (2, 3), (5, 5)])

    def test_black_and_hold(self):
        flags = events([100, 16, 16, 16])
        self.assertEqual(flags["black"]["film"], [101, 103])
        self.assertEqual(flags["identical"]["local"], [1, 3])
        self.assertIn("white", events([235]))

    def test_near_hold(self):
        self.assertIn("near_static", events([100, 100.1] * 5, changing=True))
        self.assertNotIn("near_static", events([100, 100.1] * 4, changing=True))

    def test_ramp_and_step(self):
        self.assertEqual(events(range(100, 115)), {})
        flags = events([100] * 4 + [130] * 4)
        self.assertIn("abrupt_change", flags)
        self.assertIn("exposure_step", flags)
        self.assertNotIn("pulse", flags)
        self.assertNotIn("flicker", flags)

    def test_pulses(self):
        for length in (1, 2, 3):
            flags = events([100, 100] + length * [180] + [100, 100])
            self.assertEqual(flags["pulse"]["local"], [2, 1 + length])
        self.assertNotIn("pulse", events([100, 180, 180, 180, 180, 100]))

    def test_regional_flash(self):
        frames = synthetic([100, 100, 100], changing=True)
        frames[1].y[:12] += 60
        flags = qa.review(frames, 0)["flags"]
        pulse = next(f for f in flags if f["kind"] == "pulse")
        self.assertAlmostEqual(pulse["evidence"]["local_area"], 0.1)

    def test_flicker(self):
        self.assertEqual(events([86, 90] * 3)["flicker"]["local"], [0, 5])
        self.assertNotIn("flicker", events([86, 90, 86, 90, 86]))

    def test_slow_flicker(self):
        for lag in range(2, 7):
            values = np.repeat([86, 90] * 3, lag)
            flags = qa.review(synthetic(values), 0)["flags"]
            self.assertTrue(
                any(f["kind"] == "flicker" and f["evidence"]["lag"] == lag for f in flags)
            )

    def test_chroma_pulse(self):
        frames = synthetic([96, 96, 96], changing=True)
        frames[1].uv[:60] += 40
        pulse = next(f for f in qa.review(frames, 0)["flags"] if f["kind"] == "pulse")
        self.assertAlmostEqual(pulse["evidence"]["chroma_area"], 0.5)
        self.assertEqual(pulse["evidence"]["local_area"], 0.0)

    def test_exposure_drift(self):
        flags = events(range(50, 90, 3))
        self.assertIn("exposure_drift", flags)
        self.assertNotIn("exposure_step", flags)

    def test_length(self):
        with self.assertRaises(qa.IntegrityError):
            qa.compare([{"pixels_sha256": ["00"]}], [])


class Media(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p = os.environ.get("PICTUREQA_DELIVERY")
        cls.delivery = qa.load_delivery(Path(p) if p else None)
        cls.delivery.LENGTHS = {"a": 6, "b": 6}
        cls.delivery.FRAMES = 12
        holder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(holder.cleanup)
        cls.root = Path(holder.name)
        for sid, cb in (("a", 90), ("b", 155)):
            # Same limited-range luma, different Cb. A luma-only comparator misses the swap.
            cls.run_ffmpeg(
                "-f",
                "lavfi",
                "-i",
                f"nullsrc=size=1920x1080:rate=24,geq=lum=90:cb={cb}:cr=128,setparams=range=tv:color_primaries=bt709:color_trc=bt709:colorspace=bt709",
                "-frames:v",
                "6",
                "-pix_fmt",
                "yuv420p",
                "-colorspace",
                "bt709",
                "-color_primaries",
                "bt709",
                "-color_trc",
                "bt709",
                "-color_range",
                "tv",
                "-c:v",
                "libx264",
                "-preset",
                "ultrafast",
                "-threads:v",
                "1",
                sid + ".mp4",
            )
        for seq in ("ab", "ba"):
            (cls.root / "input.txt").write_text("".join(f"file '{sid}.mp4'\n" for sid in seq))
            cls.run_ffmpeg(
                "-f",
                "concat",
                "-safe",
                "1",
                "-i",
                "input.txt",
                "-c:v",
                "copy",
                "-video_track_timescale",
                "24000",
                seq + ".mp4",
            )

    @classmethod
    def run_ffmpeg(cls, *flags):
        sp.run(
            [
                "ffmpeg",
                "-nostdin",
                "-v",
                "error",
                "-xerror",
                "-threads",
                "1",
                "-filter_threads",
                "1",
                *flags,
            ],
            cwd=cls.root,
            check=True,
        )

    def cli(self, final, name):
        out = self.root / (name + ".json")
        with (
            patch.object(qa, "load_delivery", return_value=self.delivery),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            code = qa.main(
                [str(self.root), "--final", str(self.root / final), "--report", str(out)]
            )
        return code, json.loads(out.read_bytes())

    def test_equal_remux_and_visual_warnings(self):
        code, d = self.cli("ab.mp4", "right")
        self.assertEqual(code, 0)
        self.assertEqual(d["integrity"], "exact_pixels")
        self.assertEqual(d["final"]["sequence_sha256"], d["segments_sequence_sha256"])
        self.assertEqual(d["inspect"], {"identical": 2})
        self.assertEqual(d["cuts"][0]["delta_mean_Y"], 0)
        self.assertFalse(d["cuts"][0]["identical"])
        # Independent native hash muxer confirms every byte of the first frame.
        lines = sp.check_output(
            [
                "ffmpeg",
                "-v",
                "error",
                "-threads",
                "1",
                "-i",
                self.root / "a.mp4",
                "-frames:v",
                "1",
                "-threads:v",
                "1",
                "-f",
                "framehash",
                "-hash",
                "sha256",
                "-",
            ],
            text=True,
        )
        self.assertEqual(lines.splitlines()[-1].split()[-1], d["shots"][0]["pixels_sha256"][0])

    def test_bad_order(self):
        code, d = self.cli("ba.mp4", "swap")
        self.assertEqual(code, 1)
        self.assertEqual(d["integrity"], "different_pixels")
        self.assertEqual(d["final"]["different_frames"], 12)
        self.assertEqual([x["film"] for x in d["mismatches"]], [[0, 5], [6, 11]])
        self.assertEqual([x["first_matching_reference"] for x in d["mismatches"]], [6, 0])

    def test_wrong_count(self):
        code, d = self.cli("a.mp4", "short")
        self.assertEqual(code, 1)
        self.assertEqual(d["integrity"], "decode_error")

    def test_corrupt(self):
        (self.root / "bad.mp4").write_bytes(b"bad")
        code, d = self.cli("bad.mp4", "bad")
        self.assertEqual(code, 1)
        self.assertEqual(d["integrity"], "decode_error")

    def test_partial_subset(self):
        d = qa.analyse(self.delivery, self.root, ["b"])
        self.assertEqual(d["integrity"], "segments_decoded")
        self.assertIsNone(d["final"])
        self.assertEqual(d["shots"][0]["first"], 6)
        self.assertEqual(d["cuts"], [])
        self.assertEqual(
            d["shots"][0]["file_sha256"],
            hashlib.sha256((self.root / "b.mp4").read_bytes()).hexdigest(),
        )

    def test_no_partial_verify(self):
        with self.assertRaises(ValueError):
            qa.analyse(self.delivery, self.root, ["a"], self.root / "ab.mp4")

    def test_bad_selection(self):
        for selection in ([], ["x"], ["a", "a"]):
            with self.assertRaises(ValueError):
                qa.analyse(self.delivery, self.root, selection)


if __name__ == "__main__":
    unittest.main()
