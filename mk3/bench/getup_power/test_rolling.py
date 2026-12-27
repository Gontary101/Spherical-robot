"""Integrity checks for the two rolling trials. Leave the released tests intact."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import rolling


@unittest.skipUnless(os.environ.get("GYRA_GUIDED_MK3") and os.environ.get("GYRA_CAD_TABLE"),
                     "requires the original guided sources and b30959c CAD mass export")
class Rolling(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = Path(os.environ["GYRA_GUIDED_MK3"]).resolve()
        cls.mass = Path(os.environ["GYRA_CAD_TABLE"]).resolve()
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.active = Path(tmp.name) / "active"
        cls.fixed = Path(tmp.name) / "fixed"
        for root, fixed in ((cls.active, False), (cls.fixed, True)):
            rolling.build(cls.src, cls.mass, root, fixed)

    def test_hashes(self):
        for root, digest in (
            (self.active, "0ecb94598d9e8fc73adceb4a446b99ea9891df06e7968222bf9f779aa038667a"),
            (self.fixed, "9493992748b95a2b1b152ea5ad92a338ed5a6dc280dcb846d0a6a9fe87aa0ac4"),
        ):
            self.assertFalse((root / "control").is_symlink())
            self.assertEqual(hashlib.sha256((root / "bench/rolling/take.py").read_bytes()).hexdigest(), digest)
            for name in ("tests.py", "audit.py", "shot.json", "reserve.py", "clearance.py"):
                rel = "bench/rolling/" + name
                self.assertEqual((self.src / rel).read_bytes(), (root / rel).read_bytes())
        for rel in ("control/wbc.py", "bench/rolling/control/rolling_driver.py"):
            code = (self.src / rel).read_text()
            self.assertEqual((self.active / rel).read_text(), code)
            self.assertEqual((self.fixed / rel).read_text(), code.replace("import model\n", "import design as model\n"))
        self.assertEqual((self.fixed / "sim/design.py").read_bytes(), (self.src / "sim/model.py").read_bytes())

    def child(self, root, program, *args):
        env = os.environ.copy()
        env.pop("PYTHONPATH", None)
        subprocess.run([sys.executable, "-B", "-c", program, *args], cwd=root / "bench/rolling",
                       env=env, check=True)

    def test_fixed_driver_replays_film(self):
        archive = self.src / "autonomy/tools/rolling/proof/raw.npz"
        self.assertEqual(hashlib.sha256(archive.read_bytes()).hexdigest(),
                         "235fdd16b0feeefff1410e0f937139a60cc932f7d5400e7d266e7d87af4e3cd9")
        # audit.replay checks every command, observation and reference for exact equality.
        self.child(self.fixed, """import audit, numpy, sys
with numpy.load(sys.argv[1], allow_pickle=False) as archive:
    report = audit.replay(archive)
    if report["count"] != 26000 or report["command_error"] != 0:
        raise ValueError(report)
""", archive)

    def test_crossed_snapshot(self):
        self.child(self.active, """import take, pathlib
take.snapshot(pathlib.Path.cwd().parents[1] / "candidate", copy=True)
""")
        self.child(self.fixed, """import take, sys, pathlib
try:
    take.snapshot(pathlib.Path(sys.argv[1]))
except ValueError as exc:
    if "changed candidate file control/wbc.py" not in str(exc):
        raise
else:
    raise ValueError("driver substitution not rejected")
""", self.active / "candidate")


if __name__ == "__main__":
    unittest.main()
