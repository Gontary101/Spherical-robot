"""Full layer schedule, deterministic native handoff and fade evidence checks."""
import contextlib
from copy import deepcopy
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import combine as m
import seal


class NativeVolume(unittest.TestCase):
    def setUp(self):
        cache = tempfile.TemporaryDirectory()
        self.addCleanup(cache.cleanup)
        self.root = Path(cache.name)
        raw = self.root / "out/raw"
        self.src = raw / "atmosphere/rolling"
        self.dst = raw / "cinema/rolling"
        self.control = raw / "layer-audit/rolling"
        self.program = self.root / "program.py"
        self.air = self.root / "air.py"
        self.program.write_bytes(b"fixture")
        self.air.write_bytes(b"air fixture")
        pin = patch.object(m, "AIR", m.sha(self.air))
        pin.start()
        self.addCleanup(pin.stop)
        self.meta = dict(shot="rolling", frames=384, mist=10, no_mist=False, pass_script=m.sha(self.program),
                         minimum=16, start=33.5, speed=1.0, quality=dict(w=1920, h=1080, spp=80, noise=.036))
        cfg = dict(air=m.AIR, edition=m.EDITION, script=m.PRODUCER, cadence=m.SCHEDULE, program=m.sha(self.program),
                   device=dict(device="CPU", version=[5, 0, 1], engine="CYCLES", diet=False, resolution=[1920, 1080, 100],
                               quality=self.meta["quality"], minimum=16, spp=80, noise=.036),
                   threads=8, layer=dict(sample_count=10, seed="frame", percent=50, depth_m=100),
                   planned=m.due("rolling"))
        for path in [self.src, self.dst, raw / "preflight/rolling"]:
            path.mkdir(parents=True)
            m.publish(path / "meta.json", self.meta)
        m.publish(self.src / "layers.json", cfg)
        recipe = m.sha(self.src / "layers.json")
        for k in m.cpu_due("rolling"):
            p = self.src / f"f{k:04d}_mist.exr"
            p.write_bytes(str(k).encode())
            m.publish(self.src / f"f{k:04d}.air",
                      dict(k=k, seed=k, frame=k, time=round(33.5+k/24, 8), shot="rolling", recipe=recipe,
                           rooms=["square"], mist=3., seconds=4., bytes=p.stat().st_size, sha256=m.sha(p),
                           z_range=[0, 91], light=[0, .001, .01]))
        self.backend = SimpleNamespace(__file__=self.air, DEPTH=100, rooms=lambda cam: ("square",),
                                       due=lambda k, n, cam: k in m.due("rolling"), mist=self.trace)
        self.camera = object()
        self.scene = SimpleNamespace(camera=self.camera, frame_current=354,
                                    cycles=SimpleNamespace(device="GPU", seed=354),
                                    render=SimpleNamespace(engine="CYCLES"))
        self.calls = []
        self.native = self.dst / "f0354_mist.exr"
        (self.dst / "f0354.exr").write_bytes(b"scene")

    def trace(self, scene, camera, path, samples, seed, percent):
        self.assertIs(scene, self.scene)
        self.assertIs(camera, self.camera)
        self.calls.append((samples, seed, percent))
        Path(path).write_bytes(b"GPU")
        return ("square",)

    def start(self):
        return m.hook(self.root, "rolling", self.program, self.backend, True)

    def test_native_once(self):
        consume = self.start()
        with contextlib.redirect_stdout(io.StringIO()):
            rooms = consume(self.scene, self.camera, str(self.native), samples=10, seed=354)
        self.assertEqual(rooms, ("square",))
        self.assertEqual(self.calls, [(10, 354, 50)])
        self.assertEqual(self.native.read_bytes(), b"GPU")
        self.assertFalse((self.control / "f0354.json").exists())
        with self.assertRaisesRegex(ValueError, "destination"):
            consume(self.scene, self.camera, str(self.native), samples=10, seed=354)

    def test_cache_refuses_trailing_and_missing_layers(self):
        extra = self.src / "f0354_mist.exr"
        extra.write_bytes(b"unaccepted")
        with self.assertRaisesRegex(ValueError, "cache inventory"):
            self.start()
        extra.unlink()
        (self.src / "f0352_mist.exr").unlink()
        with self.assertRaisesRegex(ValueError, "cache inventory"):
            self.start()

    def test_room_and_clock(self):
        consume = self.start()
        self.backend.rooms = lambda camera: ("lobby",)
        with self.assertRaisesRegex(ValueError, "native room"):
            consume(self.scene, self.camera, str(self.native), samples=10, seed=354)
        self.scene.cycles.seed = 352
        with self.assertRaisesRegex(ValueError, "beauty pass"):
            consume(self.scene, self.camera, str(self.native), samples=10, seed=354)
        self.assertFalse(self.calls)


class FadeProof(unittest.TestCase):
    def test_cadence(self):
        self.assertEqual(sum(len(m.cpu_due(s)) for s in m.COUNTS), 496)
        self.assertEqual([(s, k) for s in m.COUNTS for k in m.due(s) if k not in m.cpu_due(s)],
                         [("rolling", 354)])
        for s in m.COUNTS:
            self.assertTrue(set(m.WITNESSES[s]) <= set(m.cpu_due(s)))

    def test_alternate_adapters(self):
        original = "8c3264dbee4181b256e0a5c6e1ab25a5f1ea96570e1bdaf87e92a8acdf081da7"
        for sid in m.COUNTS:
            self.assertEqual(m.consumer_hash(sid, original), sid in ("lane", "desk"))
            self.assertTrue(m.consumer_hash(sid, m.sha(m.__file__)))
            self.assertFalse(m.consumer_hash(sid, "f"*64))

    def test_fade_checks_both_frames(self):
        clip = dict(shot="rolling", first=1459, images=[dict(sha256={".exr": "a"*64}) for _ in range(384)])
        clip["images"][354]["sha256"]["_mist.exr"] = "b"*64
        result = dict(shot="rolling", scope="supplementary_rolling_fade_only", within_limits=True,
                      limits=seal.LIMITS, temporal_pair=[353, 354], cpu_reference_matches_sha256=True,
                      native_gpu_matches_staged_receipt=True, native_gpu_file_also_present=True,
                      cpu=dict(sha256="fddca8910b9a6a16845724e80d2e0d240ffb7f8b62d170796583c40935add3a0",
                               light_nonzero=0, z_nonzero=269755),
                      checker_sha256=m.sha(seal.HERE / "check_fade.py"),
                      pins=dict(edition=m.EDITION, limits=seal.LIMIT_HASH, air=m.AIR),
                      gpu=dict(sha256="b"*64, z_m=[0., 27.], z_nonzero=269755), measurements={})
        for k in (353, 354):
            zone = dict(ssim=.999, de00_mean=.02, de00_p95=.1, de00_p99=.2, fail=[])
            if k == 354:
                zone.update(temporal_rms=.05, temporal_p99=.1)
            result["measurements"][str(k)] = dict(frame=1459+k, seed=k, beauty_sha256="a"*64,
                                                  changed_pixels=0, scores={z:deepcopy(zone) for z in seal.LIMITS["zones"]})
        self.assertEqual(seal.check_native(clip, result)["frames"], [353, 354])
        for k, field in [("353", "de00_p99"), ("354", "temporal_p99")]:
            altered = deepcopy(result)
            altered["measurements"][k]["scores"]["centre"][field] = 100
            with self.assertRaisesRegex(ValueError, "failed limit"):
                seal.check_native(clip, altered)
        result["gpu"]["sha256"] = "f"*64
        with self.assertRaisesRegex(ValueError, "native layer"):
            seal.check_native(clip, result)


if __name__ == "__main__":
    unittest.main()
