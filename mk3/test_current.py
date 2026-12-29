"""Model selection, full XML compilation and refusal of stale mission state."""
import hashlib
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import current


class CurrentModel(unittest.TestCase):
    def test_isolated_model(self):
        default = current.MK3 / "sim/model.py"
        before = default.read_bytes()
        with tempfile.TemporaryDirectory() as d:
            root = Path(d) / "mk3"
            current.prepare(root)
            built = (root / "sim/model.py").read_bytes()
            self.assertEqual(hashlib.sha256(built).hexdigest(), current.replay.CAD_MODEL)
            for path in ("spec.py", "control/wbc.py", "control/arm_air.npz", "sim/arm_shapes.json"):
                self.assertEqual((root / path).read_bytes(), (current.MK3 / path).read_bytes())
            with self.assertRaises(FileExistsError):
                current.prepare(root)
        self.assertEqual(before, default.read_bytes())

    def test_unverified_mass_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            table = Path(d) / "wrong.json"
            values = json.loads(current.TABLE.read_bytes())
            values["base"]["mass"] += 0.1
            table.write_text(json.dumps(values))
            with patch.object(current, "TABLE", table), self.assertRaisesRegex(ValueError, "CAD export"):
                current.prepare(Path(d) / "mk3")

    def test_compile(self):
        out = subprocess.check_output([sys.executable, "-B", current.__file__, "check"], text=True)
        self.assertIn("35.686142 kg", out)
        self.assertIn("35.6860 kg", out)
        self.assertIn(current.replay.CAD_MODEL, out)

    def test_no_saved_simulator(self):
        for arg in ("--go-on", "--go", "--go-o=other.state"):
            with self.subTest(arg=arg):
                result = subprocess.run([sys.executable, "-B", current.__file__, "play", "no_stairs", arg],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 2)
                self.assertIn("fresh mission", result.stderr)


if __name__ == "__main__":
    unittest.main()
