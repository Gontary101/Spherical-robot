"""Checks that the guided and CAD sensitivity experiments cannot be swapped."""
import os
from pathlib import Path
import runpy
import tempfile
import unittest

import inertia
import prepare

BASE = "83c8f6e88122992c46e5376bd7b9d280992fd70fd82dc3f847474d8578cbae08"
TRIAL = "67e61b2b6c16de9ba92e814c25d086a9eeb254e89f179fbaff3ecaffede00c67"


@unittest.skipUnless(os.environ.get("GYRA_GUIDED_MK3") and os.environ.get("GYRA_CAD_TABLE"),
                     "requires the original guided sources and b30959c CAD mass export")
class Inertias(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = Path(os.environ["GYRA_GUIDED_MK3"]).resolve()
        cls.mass = Path(os.environ["GYRA_CAD_TABLE"]).resolve()

    def test_isolated_manifests(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            prepare.prepare(self.src, root / "film", "p60")
            inertia.build(self.src, self.mass, root / "trial")
            run = "bench/getup/snapshot.py"
            film = runpy.run_path(str(root / "film" / run))
            trial = runpy.run_path(str(root / "trial" / run))
            old, new = root / "old", root / "new"
            self.assertEqual(film["build"](old), BASE)
            self.assertEqual(trial["build"](new), TRIAL)
            with self.assertRaisesRegex(ValueError, "candidate or source changed"):
                film["check"](new)
            with self.assertRaisesRegex(ValueError, "candidate or source changed"):
                trial["check"](old)
            before = (old / "manifest.json").read_text()
            after = (new / "manifest.json").read_text()
            self.assertEqual(before.replace(inertia.GUIDED_MODEL, inertia.CAD_MODEL), after)
            self.assertEqual((root / "film" / run).read_text().replace(inertia.GUIDED_MODEL, inertia.CAD_MODEL),
                             (root / "trial" / run).read_text())

    def test_unrecognized_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            altered = root / "altered.json"
            altered.write_bytes(self.mass.read_bytes() + b"\n")
            with self.assertRaisesRegex(ValueError, "expected the b30959c CAD mass export"):
                inertia.build(self.src, altered, root / "trial")
            self.assertFalse((root / "trial").exists())


if __name__ == "__main__":
    unittest.main()
