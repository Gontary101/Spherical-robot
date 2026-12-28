"""Conform a complete synthetic receipt chain and reject damaged evidence."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import unittest

import numpy as np

import test_combine
import audit
import combine as m
import metrics
import seal


class Chain(unittest.TestCase):
    def setUp(self):
        c = test_combine.Cases("test_paired_record")
        c.setUp()
        self.addCleanup(c.doCleanups)
        self.fixture = c
        c.meta["index"] = 2827
        for parent in (c.src, c.dst, c.raw / "preflight/lane"):
            m.publish(parent / "meta.json", c.meta)
        hook = c.start()
        self.folder = c.audit.parent
        self.frames = m.WITNESSES[c.sid]
        cpu, rec, images = [], [], []
        self.evidence = {}
        for k in range(c.meta["frames"]):
            stem = f"f{k:04d}"
            hashes = {".exr": m.sha(c.image)}
            note = dict(k=k, seed=k, frame=k, time=round(3 + k/24, 8), shot=c.sid,
                        start=c.meta["index"], rooms=["lane"], sha256=hashes)
            (c.dst / (stem + ".exr")).write_bytes(b"main pass")
            if k in m.due(c.sid):
                c.k = c.scene.frame_current = c.scene.cycles.seed = k
                c.result = c.dst / (stem + "_mist.exr")
                with redirect_stdout(io.StringIO()):
                    c.run_frame(hook)
                cpu.append(m.read(c.src / (stem + ".air")))
                rec.append(m.read(self.folder / (stem + ".json")))
                hashes["_mist.exr"] = m.sha(c.result)
                if k in self.frames:
                    scores = dict(ssim=.9991, de00_mean=.2, de00_p95=.7, de00_p99=.8, fail=[])
                    if k == self.frames[1]:
                        scores.update(temporal_rms=1.1, temporal_p99=4.5)
                    self.evidence[str(k)] = dict(settings=dict(n=note["start"]+k),
                        beauty_sha256=hashes[".exr"], cpu_rgb_sha256="b"*64, gpu_rgb_sha256="c"*64,
                        scores={z:deepcopy(scores) for z in seal.LIMITS["zones"]})
            m.publish(c.dst / (stem + ".json"), note)
            images.append(note)
        c.cfg["threads"] = 8
        self.clip = dict(source=c.meta, shot=c.sid, first=c.meta["index"], sha256="d"*64,
                         frames=c.meta["frames"], images=images)
        self.data = dict(meta=c.meta, layers=c.cfg, recipe=seal.fingerprint(c.cfg), count=len(cpu), items=cpu)
        self.pair = dict(images=rec, archive=dict(consumer=m.sha(seal.HERE / "combine.py"), shot=c.sid,
                         sha="a"*64, witnesses=list(self.frames), files=len(cpu)+len(self.frames)))
        self.report = dict(shot=c.sid, passed=True, cadence=m.due(c.sid), manifest="e"*64,
                           recipe=self.data["recipe"], limits_sha256=seal.LIMIT_HASH,
                           limits=deepcopy(seal.LIMITS), producer=m.PRODUCER, edition=m.EDITION,
                           consumer=m.sha(seal.HERE / "combine.py"), witnesses=self.evidence,
                           validator=m.sha(seal.HERE / "audit.py"), metric_code=m.sha(seal.HERE / "metrics.py"),
                           pose_error_max=0.0, optical_error_max=0.0)
        # Match the saved layer header truthfully for the production thread count.
        for group in (self.data["items"], self.pair["images"]):
            for item in group:
                item["recipe"] = self.data["recipe"]
        for item in rec:
            m.publish(self.folder / f"f{item['k']:04d}.json", item)

    def verify(self):
        return seal.reconcile("lane", self.clip, self.data, self.pair, self.report, "e"*64)

    def inspect(self):
        return audit.review(self.data, self.frames, self.fixture.dst, self.folder, "lane", self.fixture.meta)

    def test_complete(self):
        self.assertEqual(self.inspect(), [0., 0.])
        result = self.verify()
        self.assertEqual(result["layers"], 73)
        self.assertEqual(result["compared"], [0,2,94])
        self.assertAlmostEqual(result["minimum_ssim"], .9991)
        self.assertAlmostEqual(result["maxima"]["temporal_rms"], 1.1)

    def test_missing_comparison_exr(self):
        (self.folder / "f0002_mist.exr").write_bytes(b"unexpected change")
        with self.assertRaisesRegex(ValueError, "witness checksum"):
            self.inspect()

    def test_clip_layer_and_frame_consistency(self):
        changes = [(self.clip["images"][2]["sha256"], "_mist.exr", "0"*64),
                   (self.clip["images"][2]["sha256"], ".exr", "0"*64),
                   (self.clip["images"][0], "time", 1.),
                   (self.clip["images"][0], "seed", 25),
                   (self.pair["images"][-1], "pose_error", 0.001),
                   (self.pair["images"][1], "optical_error", np.nan),
                   (self.data["layers"], "threads", 2),
                   (self.pair["archive"], "witnesses", [0, 94]),
                   (self.report, "passed", False), (self.report, "manifest", "a"*64),
                   (self.report, "consumer", "0"*64), (self.report, "validator", "changed"),
                   (self.report, "metric_code", "other"), (self.report, "producer", "other")]
        for row, key, bad in changes:
            original = row[key]
            row[key] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.verify()
            row[key] = original

    def test_no_trust_in_pass_boolean(self):
        score = self.report["witnesses"]["2"]["scores"]["centre"]
        for key in (*seal.FIELDS, *seal.TEMPORAL):
            old = score.pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.verify()
            for value in (float("nan"), -1, 200, False):
                score[key] = value
                with self.subTest(key=key, bad=value), self.assertRaises(ValueError):
                    self.verify()
            score[key] = old
        score["ssim"] = 0.99499
        with self.assertRaisesRegex(ValueError, "ssim"):
            self.verify()
        score["ssim"] = .995
        self.verify()
        self.report["limits"]["ssim_min"] = .970
        with self.assertRaisesRegex(ValueError, "limits"):
            self.verify()

    def test_intermediate_record_required(self):
        self.pair["images"].pop(3)
        with self.assertRaisesRegex(ValueError, "cadence"):
            self.verify()
        self.data["items"].pop(4)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            self.inspect()


class Quality(unittest.TestCase):
    def test_colour_reference_and_identical_pair(self):
        metrics.test_formula()
        image = np.full((1080, 1920, 3), 127, dtype=np.uint8)
        out, prev = metrics.metrics(image, image, None)
        self.assertTrue(all(not row["fail"] and row["ssim"] == 1 for row in out.values()))
        self.assertEqual(float(np.abs(prev).max()), 0)
        altered = image.copy()
        altered[270:810, 480:1440] += 12
        bad, _ = metrics.metrics(image, altered, prev)
        self.assertIn("temporal_p99", bad["centre"]["fail"])
        self.assertIn("de00_mean", bad["centre"]["fail"])

    def test_limit_file_and_497_positions(self):
        self.assertEqual(m.sha(seal.HERE / "limits.json"), seal.LIMIT_HASH)
        self.assertEqual(m.sha(seal.HERE / "cadence.json"), m.SCHEDULE)
        self.assertEqual(m.sha(seal.HERE / "atmosphere.py"), m.PRODUCER)
        table = m.read(seal.HERE / "cadence.json")
        self.assertEqual(sum(len(m.due(sid)) for sid in m.COUNTS), 497)
        for sid in m.COUNTS:
            self.assertEqual(m.due(sid), table[sid]["due"])
            self.assertEqual(m.WITNESSES[sid][:2], tuple(m.due(sid)[:2]))


if __name__ == "__main__":
    unittest.main()
