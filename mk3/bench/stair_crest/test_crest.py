"""Isolation, digest and controller checks for the experimental stair bench."""

import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from stair_crest.build import MANIFEST, build, stair_transfer, verify


class CrestBuild(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_isolated_patch_and_memory(self):
        dest = self.root / "crest"
        dest.mkdir()
        build(dest)
        self.assertEqual(verify(dest), dest)
        with self.assertRaises(FileExistsError):
            build(dest)
        # Reapply the exported patch directly to an independent C6 reference.
        ref = stair_transfer.build(self.root / "reference", reference=True)
        self.assertEqual(MANIFEST["reference"]["ctl.py"], stair_transfer.BASE)
        self.assertEqual((ref / "ctl.py").read_bytes(), (stair_transfer.FROZEN / "ctl.py").read_bytes())
        subprocess.run(
            ["patch", "--batch", "--fuzz=0", "-s", "-p1", "-i", str(dest / "crest.patch")],
            cwd=ref,
            check=True,
        )
        for name in MANIFEST["reference"]:
            self.assertEqual((dest / name).read_bytes(), (ref / name).read_bytes(), name)
        for name in ("stairs.py", "roll.py"):
            code = (dest / name).read_text()
            self.assertIn("np.zeros(114)", code)
            self.assertIn("mem[96:110]", code)

    def test_changed_files_and_manifest(self):
        dest = build(self.root / "crest")
        for name in ("ctl.py", "cl.py", "mass_properties.json", "tables/cma1.npy", "crest.patch"):
            path = dest / name
            original = path.read_bytes()
            path.write_bytes(original + b"\n")
            with self.assertRaisesRegex(ValueError, "changed"):
                verify(dest)
            path.write_bytes(original)
        (dest / "manifest.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "manifest"):
            verify(dest)

    def test_physical_guards(self):
        # The controller imports modules by bare names. Keep them out of other tests.
        dest = build(self.root / "crest")
        env = dict(os.environ, NUMBA_DISABLE_JIT="1", TREAD="best", N="7", OPENBLAS_NUM_THREADS="1")
        env.pop("GYRA_MK3_MASSES", None)
        subprocess.run(
            [sys.executable, "-I", "-B", str(HERE / "_physics.py")],
            cwd=dest,
            env=env,
            check=True,
        )


if __name__ == "__main__":
    unittest.main()
