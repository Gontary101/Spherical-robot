"""Small checks that need neither a staged film nor a render."""

import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check
import export
import shared


class TestExtract(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.out = self.root / "viewer"

    def test_existing_destination(self):
        self.out.mkdir()
        with self.assertRaisesRegex(ValueError, "unused"):
            export.run(self.root / "stage", self.out)
        self.assertEqual(list(self.out.iterdir()), [])

    def test_stage_protected(self):
        with self.assertRaisesRegex(ValueError, "within"):
            export.run(self.root, self.out)

    def test_invalid_input_never_reaches_sampler(self):
        with patch.object(export, "sample") as sampler:
            with self.assertRaises((ValueError, FileNotFoundError, RuntimeError, SystemExit)):
                export.run(self.root / "stage", self.out)
            sampler.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_partial_run(self):
        with (
            patch.object(export, "verify_stage", return_value=({}, {})),
            patch.object(export, "sample", side_effect=ValueError("incomplete")),
            self.assertRaisesRegex(ValueError, "incomplete"),
        ):
            export.run(self.root / "stage", self.out)
        self.assertEqual(list(self.root.iterdir()), [])

    def test_changed_manifest_rejected_before_decode(self):
        (self.root / "manifest.json").write_bytes(b"edited")
        with self.assertRaisesRegex(ValueError, "manifest.json differs"):
            check.check(self.root)

    def test_comparison_uses_decompressed_contents(self):
        a = self.root / "manifest.json"
        a.write_bytes(b"{}")
        (self.root / "robot.bin").write_bytes(b"abc")
        shared.compress(self.root)
        shared.check_compressed(self.root, "robot.bin")
        shared.check_compressed(self.root, a.name)
        for replacement in (b"[]", b"!"):
            a.write_bytes(replacement)
            with self.assertRaisesRegex(ValueError, "gzip"):
                shared.check_compressed(self.root, a.name)
