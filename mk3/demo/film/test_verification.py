"""Diagnostic frame checks must never issue a full-shot receipt. No image generation."""
import importlib.util
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if importlib.util.find_spec("bpy"):
    import verify


@unittest.skipUnless(importlib.util.find_spec("bpy"), "Blender Python required")
class VerificationTests(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.receipt = Path(folder, "verified.json")
        self.report = Path(folder, "verify.json")
        shot = dict(id="sample", scene="studio", n=4)
        self.enterContext(patch.multiple(verify.FS, OUT=folder, film=lambda: dict(shots=[shot]), inputs=lambda _: {}))
        self.enterContext(patch.object(verify.touch, "test", return_value=0))
        self.enterContext(patch.object(verify, "test", return_value=0))
        self.enterContext(patch.object(verify, "check", side_effect=self.complete))
        self.enterContext(redirect_stdout(io.StringIO()))

    @staticmethod
    def complete(film, shot, every, log):
        log["world"] = "mocked world"
        log["coverage"] = {shot["id"]: dict(method="meshes", frames=shot["n"])}
        return []

    def invoke(self, *args):
        with patch.object(verify.sys, "argv", ["verify.py", "--", "sample", "--every", "1", *args]):
            with self.assertRaises(SystemExit) as result:
                verify.main()
        return result.exception.code

    def test_receipt_records_measured_coverage(self):
        self.assertEqual(self.invoke(), 0)
        data = json.loads(self.receipt.read_text())["sample"]
        self.assertEqual(data["coverage"], dict(method="meshes", frames=4))
        self.assertEqual(data["coverage"], json.loads(self.report.read_text())["coverage"]["sample"])

    def test_diagnostics_cannot_replace_the_receipt(self):
        for args in (("--sink", ".02"), ("--frames", "2"), ("--only", "0,1"),
                     ("--only", "0,1", "--sink", ".02", "--amend")):
            with self.subTest(args=args):
                self.receipt.write_text("{}")
                self.assertNotEqual(self.invoke(*args), 0)
                self.assertEqual(self.receipt.read_text(), "{}")

    def test_short_exposure_keeps_original_guard(self):
        guard = (-.25, 0., .25)
        for camera, expected in (({}, [guard]), ({"shutter": .12}, [(-.06, 0., .06), guard]),
                                 ({"shutter": .3}, [(-.15, 0., .15), guard])):
            shot = dict(camera=camera)
            saved = verify.steps.AT
            with patch.object(verify.steps, "film", side_effect=lambda *args: [verify.steps.AT]):
                self.assertEqual(verify.exposure_steps({}, shot, None, None), expected)
            self.assertIs(verify.steps.AT, saved)

    def test_failed_check_restores_clock(self):
        saved = verify.steps.AT
        with patch.object(verify.steps, "film", side_effect=ValueError("incomplete")):
            with self.assertRaisesRegex(ValueError, "incomplete"):
                verify.exposure_steps({}, dict(camera=dict(shutter=.12)), None, None)
        self.assertIs(verify.steps.AT, saved)


if __name__ == "__main__":
    unittest.main()
