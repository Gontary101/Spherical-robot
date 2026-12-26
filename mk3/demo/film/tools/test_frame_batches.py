"""Contract tests on byte markers only. No images, Blender runs or video creation."""
from pathlib import Path
import io
import json
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch, Mock

sys.path.insert(0, str(Path(__file__).parent.resolve()))
import frame_batches as batch
import final_stream as stream


class FrameBatches(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        home = self.home = Path(tmp.name)
        root = self.raw = home / "raw/final/sample"
        root.mkdir(parents=True)
        self.dest = home / "transfer"
        self.check = home / "inspect"
        self.file = home / "edit.json"
        s = self.s = dict(id="sample", scene="packed", world="evaluated", n=6,
                          start=0, made_of={"shot": "camera-1"}, rooms=[["square"]] * 6,
                          mist=[0, 2, 4, 5])
        self.contract = dict(format=1, gate="clear", shots=[s], frames=6, fps=24, block=2, width=1920, height=1080)
        self.contract["sha256"] = batch.identity(self.contract)
        self.file.write_text(json.dumps(self.contract))
        (root / "inputs.json").write_text(json.dumps(dict(s["made_of"], world=s["scene"])))
        for k in range(s["n"]):
            stub = b"not an image"
            mist = k in s["mist"]
            (root / f"f{k:04d}.exr").write_bytes(stub)
            if mist:
                (root / f"f{k:04d}_mist.exr").write_bytes(stub)
            data = dict(quality_profile=batch.expected_profile("OPTIX"), shot=s["id"], frame=k, seed=k,
                        gpu="T4", gpu_name="Tesla T4", card=1234, rooms=s["rooms"][k], world=s["world"], scene=s["scene"],
                        made_of=s["made_of"], bytes=len(stub), mist_bytes=len(stub) if mist else 0)
            (root / f"f{k:04d}.json").write_text(json.dumps(data))

    def publish(self, a=0, b=2):
        return batch.pack(self.raw, self.dest, self.contract, self.s, a, b)[0]

    def test_ranges_and_neighbours(self):
        release = batch.contract(self.file)
        ranges = list(batch.batches(release))
        self.assertEqual([(a, b) for s, a, b in ranges], [(0, 2), (2, 4), (4, 6)])
        cards, seen = {}, {}
        for s, a, b in ranges:
            archive = self.publish(a, b)
            dest = self.check / str(a)
            info = batch.unpack(archive, dest, release, s, a, b)
            stream.accept(info, cards, seen)
            if b < s["n"]:
                self.assertTrue((dest / f"f{b:04d}_mist.exr").is_file())
        self.assertEqual(len(seen), 16)

    def test_missing_neighbour(self):
        (self.raw / "f0002_mist.exr").unlink()
        with self.assertRaises((ValueError, FileNotFoundError)):
            self.publish()

    def test_short_frame(self):
        (self.raw / "f0001.exr").write_bytes(b"partial")
        with self.assertRaisesRegex(ValueError, "truncated"):
            self.publish()

    def test_wrong_inputs(self):
        (self.raw / "inputs.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "worker"):
            self.publish()

    def test_mixed_gpu(self):
        p = self.raw / "f0001.json"
        p.write_text(json.dumps(dict(batch.read(p), gpu="L4", gpu_name="NVIDIA L4")))
        with self.assertRaisesRegex(ValueError, "different GPU"):
            self.publish()

    def test_same_suffix_different_gpu(self):
        p = self.raw / "f0001.json"
        p.write_text(json.dumps(dict(batch.read(p), gpu_name="Another T4")))
        with self.assertRaisesRegex(ValueError, "different GPU"):
            self.publish()

    def test_missing_gpu_memory(self):
        p = self.raw / "f0001.json"
        p.write_text(json.dumps(dict(batch.read(p), card=0)))
        with self.assertRaisesRegex(ValueError, "GPU unconfirmed"):
            self.publish()

    def test_gpu_presence_alone_is_insufficient(self):
        p = self.raw / "f0001.json"
        original = batch.read(p)
        changes = dict(quality="check", device="CPU", backend="NONE", diet=True, version=[5, 0, 0],
                       resolution=[960, 540, 100], spp=64, minimum=16, noise=.04, adaptive=False, tree=False,
                       sequence="TABULATED_SOBOL", lights="FORWARD_PATH_TRACING", denoising=False,
                       prefilter="FAST", quality_denoise="BALANCED", passes="RGB", gpu_denoise=False)
        for key, value in changes.items():
            with self.subTest(key=key):
                altered = dict(original["quality_profile"], **{key: value})
                p.write_text(json.dumps(dict(original, quality_profile=altered)))
                with self.assertRaisesRegex(ValueError, "GPU quality profile"):
                    self.publish()
        p.write_text(json.dumps(dict(original, quality_profile=None)))
        with self.assertRaisesRegex(ValueError, "GPU quality profile"):
            self.publish()

    def test_reject_foreign_receipt(self):
        p = self.raw / "f0001.json"
        original = batch.read(p)
        for field, value in (("shot", "other"), ("frame", 2), ("seed", 3), ("frame", True)):
            p.write_text(json.dumps(dict(original, **{field: value})))
            with self.assertRaisesRegex(ValueError, "misplaced frame"):
                self.publish()

    def test_backend_change(self):
        p = self.raw / "f0001.json"
        p.write_text(json.dumps(dict(batch.read(p), quality_profile=batch.expected_profile("CUDA"))))
        with self.assertRaisesRegex(ValueError, "different GPU"):
            self.publish()

    def test_conflicting_context(self):
        x = self.publish()
        i = batch.unpack(x, self.check / "a", self.contract, self.s, 0, 2)
        cards, seen = {}, {}
        stream.accept(i, cards, seen)
        with self.assertRaisesRegex(ValueError, "changed GPU"):
            stream.accept(dict(i, gpu="L4"), cards, seen)
        with self.assertRaisesRegex(ValueError, "changed GPU"):
            stream.accept(dict(i, backend="CUDA"), cards, seen)
        (self.raw / "f0002.exr").write_bytes(b"a different!")
        y = self.publish(2, 4)
        j = batch.unpack(y, self.check / "b", self.contract, self.s, 2, 4)
        with self.assertRaisesRegex(ValueError, "conflicting context"):
            stream.accept(j, cards, seen)

    def test_transport_corruption(self):
        p = self.publish()
        p.write_bytes(p.read_bytes()[:-1])
        with self.assertRaisesRegex(ValueError, "transfer mismatch"):
            batch.unpack(p, self.check, self.contract, self.s, 0, 2)

    def test_wrong_member(self):
        p = self.publish()
        with tarfile.open(p, "a") as tar:
            q = tarfile.TarInfo("../wrong")
            q.size = 1
            tar.addfile(q, io.BytesIO(b"x"))
        p.with_suffix(".sha256").write_text(f"{batch.digest(p)}  {p.name}\n")
        with self.assertRaisesRegex(ValueError, "member"):
            batch.unpack(p, self.check, self.contract, self.s, 0, 2)
        self.assertFalse((self.home / "wrong").exists())

    def test_wrong_edit(self):
        self.file.write_text(json.dumps(dict(self.contract, frames=7)))
        with self.assertRaisesRegex(ValueError, "changed edit"):
            batch.contract(self.file)

    def test_no_mist_boundary(self):
        for k in (0, 2):
            self.s["rooms"][k] = []
            self.s["mist"].remove(k)
        names = list(batch.members(self.s, 0, 2))
        self.assertIn("f0002.exr", names)
        self.assertNotIn("f0002_mist.exr", names)

    def test_preview_pixels(self):
        finish = Mock()
        finish.exr.return_value = stream.np.empty((0, 0, 3))
        with patch.dict(sys.modules, {"finish": finish, "air": Mock()}):
            with self.assertRaisesRegex(ValueError, "scene pixels"):
                stream.inspect_pixels(self.raw, ["f0002.exr"])

    def test_nonfinite_mist(self):
        air = Mock()
        air.read.return_value = None, stream.np.broadcast_to(stream.np.nan, (540, 960))
        with patch.dict(sys.modules, {"finish": Mock(), "air": air}):
            with self.assertRaisesRegex(ValueError, "mist depth"):
                stream.inspect_pixels(self.raw, ["f0002_mist.exr"])

    def test_lost_batch(self):
        with self.assertRaises(TimeoutError):
            stream.await_archive(self.dest / "missing.tar", 0)

    def test_no_seal_on_failed_preflight(self):
        with patch.object(stream.preflight, "inspect", return_value={"status": "blocked"}):
            with self.assertRaisesRegex(ValueError, "blocked"):
                stream.catalogue(24)

    def test_reject_short_output(self):
        with patch.object(stream.subprocess, "check_output",
                          return_value=b'{"streams":[{"codec_name":"h264","width":1920,"height":1080,"pix_fmt":"yuv420p","avg_frame_rate":"24/1","nb_read_frames":"5"}]}'):
            with self.assertRaisesRegex(ValueError, "nb_read_frames"):
                stream.inspect_video(self.home / "absent.mp4", dict(self.contract, width=1920, height=1080))


if __name__ == "__main__":
    unittest.main()
