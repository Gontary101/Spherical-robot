"""Regression cases for the editorial guardrails. No media required."""

import itertools
import unittest

from subtitles import FRAMES, HERE, RATE, clock, read, timeline, timing


class Cues(unittest.TestCase):
    def setUp(self):
        self.items = read(HERE / "cues.json")
        frames = (
            72,
            216,
            53,
            62,
            58,
            86,
            60,
            120,
            156,
            192,
            96,
            168,
            120,
            384,
            192,
            240,
            96,
            163,
            144,
            149,
            144,
            72,
        )
        at = 0
        shots = []
        for k, n in zip(self.items, frames, strict=True):
            shots.append(
                {
                    "id": k,
                    "frames": n,
                    "start": at,
                    "source": {"lane": "follow_leg4", "people": "round_people"}.get(k,""),
                    "from_s": 4.75 if k=="people" else 0,
                    "sample_in": at * 2000,
                    "sample_out_exclusive": (at + n) * 2000,
                }
            )
            at += n
        self.journal = {"fps": RATE, "frames": FRAMES, "shots": shots, "samples": FRAMES * 2000,
                         "master": {"sample_rate":48000, "duration_samples":FRAMES * 2000}}

    def test_exact(self):
        result = timeline(self.journal, self.items)
        self.assertEqual(len(result), 33)
        self.assertEqual((result[0][1], result[-1][2]), (125, 126458))
        for a, b in itertools.pairwise(result):
            self.assertGreaterEqual(b[1] - a[2], 83)
        for f in range(FRAMES):
            start, end = timing(f, f + 1)
            self.assertGreaterEqual(start * RATE, f * 1000)
            self.assertLessEqual(end * RATE, (f + 1) * 1000)
        self.assertEqual(clock(64853), "00:01:04.853")

    def test_wrong_market(self):
        self.journal["shots"][-2]["source"] = "round_lane"
        with self.assertRaisesRegex(ValueError, "cooperative"):
            timeline(self.journal, self.items)

    def test_old_people(self):
        self.journal["shots"][11]["from_s"] = 1.2
        with self.assertRaisesRegex(ValueError, "pedestrian take"):
            timeline(self.journal, self.items)

    def test_people_message(self):
        self.items["people"][2][1][0] -= 1
        with self.assertRaisesRegex(ValueError, "pedestrian message"):
            timeline(self.journal, self.items)

    def test_audio_offset(self):
        self.journal["shots"][11]["sample_in"] += 1
        with self.assertRaisesRegex(ValueError, "audio cut"):
            timeline(self.journal, self.items)

    def test_video_packet_clock(self):
        from check_video import CHAPTERS, verify
        meta = {"streams": [
            {"codec_type": "audio", "sample_rate": "48000", "channels": 2, "start_time": "0"},
            {"codec_type": "video", "avg_frame_rate": "24/1", "time_base":"1/24000",
             "width": 1920, "height":1080},
        ], "chapters":[{"time_base":"1/24", "start":s["start"],
                        "tags":{"title":CHAPTERS[s["id"]][0]}}
                       for s in self.journal["shots"] if s["id"] in CHAPTERS]}
        packets = [{"pts":i*1000} for i in reversed(range(FRAMES))]
        self.assertEqual(verify(meta, packets, self.journal)["video_pts"], FRAMES)
        packets[-3]["pts"] += 1
        with self.assertRaisesRegex(ValueError, "presentation clock"):
            verify(meta, packets, self.journal)

    def test_jumped_frame(self):
        self.journal["shots"][2]["start"] += 1
        with self.assertRaisesRegex(ValueError, "edit"):
            timeline(self.journal, self.items)

    def test_readability(self):
        cue = self.items["r_parts"][2][0]
        for x in (
            "A\nB\nC",
            "x" * 38,
            "x" * 30 + "\n" + "x" * 30,
            "<i>titre</i>",
            "  titre",
        ):
            cue[2] = x
            with self.assertRaises(ValueError):
                timeline(self.journal, self.items)

    def test_crossed_cut(self):
        self.items["r_parts"][2][0][1] = 73
        with self.assertRaisesRegex(ValueError, "cut"):
            timeline(self.journal, self.items)

    def test_overlap(self):
        self.items["rolling"][2][1][0] = 63
        with self.assertRaisesRegex(ValueError, "gap"):
            timeline(self.journal, self.items)


if __name__ == "__main__":
    unittest.main()
