"""Small, isolated fixtures for the phase boundary. No Blender install, dataset or remote session."""
import contextlib
import io
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

import combine as m


class Cases(unittest.TestCase):
    def setUp(self):
        cache = tempfile.TemporaryDirectory()
        self.addCleanup(cache.cleanup)
        self.base = Path(cache.name)
        self.raw = self.base / "out/raw"
        self.sid = "lane"
        self.k = 2
        self.src = self.raw / "atmosphere/lane"
        self.dst = self.raw / "cinema/lane"
        self.program = self.base / "program.py"
        self.program.write_bytes(b"fixture")
        self.lib = self.base / "air.py"
        self.lib.write_bytes(b"fixture for the air import")
        self.air = SimpleNamespace(__file__=self.lib, DEPTH=100, rooms=lambda c: ("lane",),
                                   due=lambda k, n, c: k in m.due("lane"), mist=self.witness)
        pin = patch.object(m, "AIR", m.sha(self.lib))
        pin.start()
        self.addCleanup(pin.stop)
        self.meta = {"shot": "lane", "frames": 144, "mist": 10, "no_mist": False, "pass_script": m.sha(self.program),
                     "minimum": 16, "start": 3.0, "speed": 1.0, "quality": dict(w=1920, h=1080, spp=80, noise=.036)}
        for path in [self.src, self.dst, self.raw / "preflight/lane"]:
            path.mkdir(parents=True)
            m.publish(path / "meta.json", self.meta)
        self.cfg = dict(air=m.AIR, edition=m.EDITION, script=m.PRODUCER, cadence=m.SCHEDULE, program=m.sha(self.program),
                        device=dict(device="CPU", version=[5, 0, 1], engine="CYCLES", diet=False, resolution=[1920, 1080, 100],
                                    quality=self.meta["quality"], minimum=16),
                        layer=dict(sample_count=10, seed="frame", percent=50, depth_m=100), planned=m.due("lane"))
        m.publish(self.src / "layers.json", self.cfg)
        recipe = m.sha(self.src / "layers.json")
        self.camera = SimpleNamespace(matrix_world=[[1., 0, 0, 12.65], [0, 1, 0, 26.8], [0, 0, 1, 5.25], [0, 0, 0, 1]],
                                      data=SimpleNamespace(lens=36., dof=SimpleNamespace(focus_distance=5., aperture_fstop=9.)))
        self.scene = SimpleNamespace(camera=self.camera, frame_current=self.k, cycles=SimpleNamespace(seed=self.k, device="GPU"),
                                     render=SimpleNamespace(engine="CYCLES"))
        for k in m.due(self.sid):
            target = self.src / f"f{k:04d}_mist.exr"
            target.write_bytes(f"unique fixture {k}".encode())
            item = dict(shot=self.sid, recipe=recipe, k=k, seed=k, frame=k, time=round(3 + k/24, 8), rooms=["lane"],
                        seconds=36.0, mist=34.0, z_range=[0, 98.], light=[0, .02, 2.], bytes=target.stat().st_size,
                        sha256=m.sha(target), camera=self.camera.matrix_world, optical=[36., 5., 9.])
            m.publish(self.src / f"f{k:04d}.air", item)
        self.first = self.src / "f0002_mist.exr"
        self.image = self.dst / "f0002.exr"
        self.image.write_bytes(b"main pass")
        self.result = self.dst / self.first.name
        self.audit = self.raw / "layer-audit/lane/f0002.json"

    def witness(self, scene, camera, path, samples, seed, percent):
        self.assertEqual((samples, seed, percent), (10, self.k, 50))
        Path(path).write_bytes(b"separate GPU measurement")
        return ("lane",)

    def start(self):
        return m.hook(self.base, self.sid, self.program, self.air, True)

    def run_frame(self, hook=None, samples=10):
        with contextlib.redirect_stdout(io.StringIO()):
            return (hook or self.start())(self.scene, self.camera, str(self.result), samples=samples, seed=self.k)

    def test_schedule(self):
        self.assertEqual([len(m.due(x)) for x in ("zebra", "rolling", "desk", "lane")], [97, 178, 149, 73])
        for sid in m.COUNTS:
            self.assertEqual(m.due(sid), sorted(set(m.due(sid))))
            self.assertTrue(set(m.WITNESSES[sid]) <= set(m.due(sid)))
        self.assertEqual(m.due("rolling")[-1], 354)
        self.assertNotIn(355, m.due("rolling"))
        self.assertEqual(m.due("lane")[-1], 143)

    def test_paired_record(self):
        self.assertEqual(self.run_frame(), ("lane",))
        self.assertTrue(self.result.samefile(self.first))
        audit = m.read(self.audit)
        self.assertEqual(audit["pose_error"], 0)
        self.assertEqual(audit["cpu_sha256"], m.sha(self.first))
        self.assertEqual(audit["gpu_sha256"], m.sha(self.audit.parent / self.first.name))
        self.assertNotEqual(audit["cpu_sha256"], audit["gpu_sha256"])
        with self.assertRaisesRegex(ValueError, "destination"):
            self.run_frame()

    def test_corrupt_layer(self):
        call = self.start()
        self.first.write_bytes(b"wrong data")
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.run_frame(call)
        self.assertFalse(self.result.exists())
        self.assertFalse(self.audit.exists())
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.start()

    def test_missing_last_frame(self):
        (self.src / "f0143.air").unlink()
        with self.assertRaisesRegex(ValueError, "inventory"):
            self.start()

    def test_scene_clock(self):
        self.scene.frame_current = 3
        with self.assertRaisesRegex(ValueError, "beauty"):
            self.run_frame()

    def test_missing_full_resolution(self):
        self.image.unlink()
        with self.assertRaisesRegex(ValueError, "base frame"):
            self.run_frame()

    def test_bad_pose(self):
        self.camera.matrix_world[0][3] += .0001
        with self.assertRaisesRegex(ValueError, "alignment"):
            self.run_frame()

    def test_bad_focus(self):
        self.camera.data.dof.focus_distance -= .001
        with self.assertRaisesRegex(ValueError, "alignment"):
            self.run_frame()

    def test_non_finite(self):
        self.camera.matrix_world[0][3] = float("nan")
        with self.assertRaisesRegex(ValueError, "values"):
            self.run_frame()

    def test_measurement_count(self):
        with self.assertRaisesRegex(ValueError, "volume settings"):
            self.run_frame(samples=9)

    def test_wrong_space(self):
        self.air.rooms = lambda c: ("square",)
        with self.assertRaisesRegex(ValueError, "volume timing"):
            self.run_frame()

    def test_wrong_producer(self):
        m.publish(self.src / "layers.json", self.cfg | {"script": "00112233"})
        with self.assertRaisesRegex(ValueError, "producer"):
            self.start()

    def test_mismatched_metadata(self):
        m.publish(self.src / "meta.json", self.meta | {"start": 0.1})
        with self.assertRaisesRegex(ValueError, "shot inputs"):
            self.start()

    def test_wrong_resolution(self):
        self.cfg["device"]["resolution"] = [1280, 720, 100]
        m.publish(self.src / "layers.json", self.cfg)
        with self.assertRaisesRegex(ValueError, "scene"):
            self.start()

    def test_mismatched_seed(self):
        path = self.src / "f0002.air"
        m.publish(path, m.read(path) | {"seed": 1})
        with self.assertRaisesRegex(ValueError, "frame"):
            self.start()

    def test_wrong_time(self):
        path = self.src / "f0002.air"
        m.publish(path, m.read(path) | {"time": 3.2})
        with self.assertRaisesRegex(ValueError, "recording time"):
            self.start()

    def test_stale_program(self):
        self.program.write_bytes(b"new")
        with self.assertRaisesRegex(ValueError, "pass"):
            self.start()


if __name__ == "__main__":
    unittest.main()
