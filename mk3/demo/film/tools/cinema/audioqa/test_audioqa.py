"""Numerical and edition regression tests. No media or encoder needed."""

import json

from pathlib import Path
import tempfile
import unittest

import numpy as np

import audioqa as qa


def packets():
    result = []
    for t in range(-qa.AAC, qa.SAMPLES, qa.AAC):
        result.append(dict(pts=t, dts=t, duration=min(qa.AAC, qa.SAMPLES-t),
                           flags="K__", data_hash="SHA256:" + "00"*32))
    result[0].update(flags="KD_", side_data_list=[
        dict(side_data_type="Skip Samples", skip_samples=qa.AAC, discard_padding=0)])
    return result


class Edition(unittest.TestCase):
    def test_audio_control_belongs_to_delivery_edition(self):
        folder = Path(__file__).resolve().parent
        edition = json.loads((folder.parent / "edition.json").read_bytes())
        witness = json.loads((folder / "rehearsal.json").read_bytes())
        self.assertEqual(qa.WAV_SHA, edition["audio"])
        self.assertEqual(qa.JOURNAL_SHA, edition["sound_journal"])
        self.assertEqual(witness["wave_sha256"], qa.WAV_SHA)
        self.assertEqual(witness["journal_sha256"], qa.JOURNAL_SHA)
        self.assertTrue(witness["passed"])
        audio = witness["cases"]["control"]["audio"]
        self.assertEqual(audio["packets_sha256"], qa.PACKETS_SHA)
        self.assertTrue(audio["matches_control"])


class Clocks(unittest.TestCase):
    def test_video_reordering_and_duplicate(self):
        st = dict(codec_name="h264", start_pts=0, time_base="1/24000", duration_ts=3043000)
        data = [dict(pts=i * 1000) for i in reversed(range(3043))]
        self.assertEqual(qa.video_clock(st, data)["frames"], 3043)
        data[160] = data[161]
        with self.assertRaises(qa.IntegrityError):
            qa.video_clock(st, data)

    def test_aac_trim_and_packet_digest(self):
        data = packets()
        clock = qa.packet_clock(data)
        self.assertEqual(clock["packets"], 5945)
        self.assertEqual(clock["final_pairs"], 368)
        self.assertEqual(clock["pairs"], 6086000)
        data[7]["data_hash"] = "SHA256:" + "01"*32
        self.assertNotEqual(clock["packets_sha256"], qa.packet_clock(data)["packets_sha256"])

    def test_faults_with_equal_container_length(self):
        for index, field, value in [(0, "side_data_list", []), (-1, "duration", 1024),
                                    (2300, "pts", 2300*1024), (5, "dts", 0), (12, "flags", "KD_"),
                                    (6, "flags", "KC_"), (2, "duration", 1023)]:
            with self.subTest(index=index, field=field):
                data = packets()
                data[index][field] = value
                with self.assertRaises(qa.IntegrityError):
                    qa.packet_clock(data)

    def test_missing_priming(self):
        with self.assertRaises(qa.IntegrityError):
            qa.packet_clock(packets()[1:])

    def test_unknown_reference(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "unknown"
            p.write_bytes(b"unknown")
            with self.assertRaisesRegex(qa.IntegrityError, "Unknown WAV"):
                qa.reference(p, p)
            with self.assertRaises(FileExistsError):
                qa.save(p, {})


class Comparison(unittest.TestCase):
    def test_fft_valid_support_matches_direct_search(self):
        # Aperiodic numerical arrays, with neither a waveform file nor an encoder.
        rng = np.random.default_rng(16)
        x = rng.standard_normal((83, 2))
        for lag in (-16, -7, 0, 3, 16):
            y = rng.standard_normal((115, 2))
            y[16+lag:16+lag+len(x)] = x
            row = qa.local_lag(x, y, radius=16)
            expected = []
            for i in range(33):
                v = y[i:i+len(x)]
                expected.append(np.sum(x*v) / np.sqrt(np.sum(x*x)*np.sum(v*v)))
            self.assertEqual(row["lag"], lag)
            self.assertAlmostEqual(row["best"], max(expected), places=11)
            self.assertAlmostEqual(row["zero"], expected[16], places=11)

    def test_last_partial_block_and_quiet(self):
        x = np.zeros((10*qa.BLOCK + 59, 2), dtype=np.float32)
        self.assertFalse(qa.continuity(x, x)["failures"])
        y = x.copy()
        y[-1, 0] = .25
        row = qa.continuity(x, y)["failures"]["intrusion"]["first"]
        self.assertEqual(row["pair"], len(y)-qa.BLOCK)
        self.assertEqual(row["channel"], "L")

    def test_channel_errors(self):
        x = np.ones((11520, 2), dtype=np.float32) * .01
        y = x.copy()
        y[511:983, 1] = 0
        self.assertEqual(qa.continuity(x, y)["failures"]["hole"]["first"]["channel"], "R")
        self.assertIn("residual", qa.continuity(x, -x)["failures"])
        self.assertFalse(qa.continuity(x, x)["failures"])

    def test_short_local_lag_at_cut(self):
        rng = np.random.default_rng(17)
        x = rng.standard_normal((72000, 2)).astype(np.float32) * .01
        y = x.copy()
        y[29000:43000] = x[28760:42760]
        shots = [("a", 0, 36000), ("b", 36000, len(x))]
        result = qa.synchronization(x, y, shots)
        self.assertGreater(result["failed"], 0)
        self.assertLess(result["failed"], result["active"])
        self.assertEqual(result["joins"]["b"]["lag"], 240)

    def test_hole_without_lag(self):
        x = np.random.default_rng(18).standard_normal((36000, 2)).astype(np.float32) * .01
        y = x.copy()
        y[14000:15920, 1] = 0
        levels = dict(integrated_LUFS=-16, peak_dBTP=-2)
        result = qa.compare(x, y, [], levels)
        self.assertIn("hole", result["issues"])
        self.assertIn("correlation", result["issues"])
        self.assertNotIn("sync", result["issues"])

    def test_channel_swap(self):
        x = np.random.default_rng(19).standard_normal((24000, 2)).astype(np.float32) * .01
        levels = dict(integrated_LUFS=-16, peak_dBTP=-2)
        self.assertIn("channel_fidelity", qa.compare(x, x[:, ::-1], [], levels)["issues"])

    def test_meter_gates_and_polarity(self):
        x = np.ones((24000, 2), dtype=np.float32) * .01
        levels = dict(integrated_LUFS=-16.25, peak_dBTP=-1.1)
        self.assertFalse(qa.compare(x, x, [], levels)["issues"])
        for bad in [dict(levels, peak_dBTP=-1), dict(levels, integrated_LUFS=-15.7)]:
            self.assertIn("loudness_or_peak", qa.compare(x, x, [], bad)["issues"])
        self.assertIn("channel_fidelity", qa.compare(x, -x, [], levels)["issues"])


if __name__ == "__main__":
    unittest.main()
