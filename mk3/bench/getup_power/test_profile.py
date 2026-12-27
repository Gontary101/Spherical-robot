"""Integrity checks using a pristine guided mk3 directory in GYRA_GUIDED_MK3."""
from hashlib import sha256
import json
import os
from pathlib import Path
import tempfile
import unittest

import prepare
import recheck


@unittest.skipUnless(os.environ.get("GYRA_GUIDED_MK3"), "set GYRA_GUIDED_MK3 to the pristine guided mk3 directory")
class Recovery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.src = Path(os.environ["GYRA_GUIDED_MK3"]).resolve()

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_patch_digests(self):
        for profile, expected in {
            "p64":  "46eb5bd2d486f0c60a247ec6d377c285420678376d11699119572aba76a85848",
            "p64b": "1f07a7e0110a0b6b93e42c816b499bc21a1499c61302263d83c66130d5d277de",
            "p60":  "419325e82376b986e0206b74f27e9e20587179bbc735a64fa18a75f59ecee6f1",
        }.items():
            self.assertEqual(sha256(prepare.patch(self.src, profile).encode()).hexdigest(), expected)

    def test_untouched_rules_and_separate_fixture(self):
        for reverse in (False, True):
            root = self.root / str(reverse)
            prepare.prepare(self.src, root, "p60", reverse)
            for name in ("audit.py", "snapshot.py", "control/recovery_sensor.py"):
                rel = "bench/getup/" + name
                self.assertEqual((self.src / rel).read_bytes(), (root / rel).read_bytes())
            harness = root / "bench/getup/take.py"
            if reverse:
                self.assertEqual(sha256(harness.read_bytes()).hexdigest(),
                                 "e3a3dbd7452c0fc6a1e2a32c471225d102305f0350d44637e62d91ca498bf0be")
            else:
                self.assertEqual(harness.read_bytes(), (self.src / "bench/getup/take.py").read_bytes())
            with self.assertRaises(FileExistsError):
                prepare.prepare(self.src, root, "p60", reverse)

    def test_bad_evidence_before_replay(self):
        (self.root / "getup.json").write_text("{}")
        (self.root / "evidence.json").write_text(json.dumps({"files": {"getup.json": "invalid"}}))
        with self.assertRaisesRegex(ValueError, "getup.json does not match"):
            recheck.recover(self.src, self.root, self.root / "run", None)
        self.assertFalse((self.root / "run").exists())


if __name__ == "__main__":
    unittest.main()
