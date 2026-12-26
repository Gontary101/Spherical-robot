"""The recorded sources must unambiguously identify each controller input."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import campus_bundle as cb


class ControllerSource(unittest.TestCase):
    def setUp(self):
        cache = tempfile.TemporaryDirectory()
        self.addCleanup(cache.cleanup)
        root = Path(cache.name)
        self.args = SimpleNamespace(table=root/"mass.json", output=root/"package.zip",
                                    sha256=cb.digest(b"mass"), checkpoints=False,
                                    nav="nav", world="world", control="base", climb="terrain")
        self.args.table.write_bytes(b"mass")
        self.climb = "mk3/control/climb.py"
        self.base = {self.climb: b"old", "mk3/control/wbc.py": b"original",
                     "mk3/control/arm_air.npz": b"table", "mk3/control/lowlevel.py": b"driver"}

    def bundle(self, terrain):
        def collect(rev, patterns):
            if rev == "base":
                self.assertEqual(patterns, cb.CONTROL)
                return rev, dict(self.base)
            if rev == "terrain":
                self.assertEqual(patterns, (self.climb,))
                return rev, terrain
            return rev, {}
        with patch.object(cb, "collect", collect), redirect_stdout(io.StringIO()):
            cb.package(self.args)

    def test_isolated_source(self):
        self.bundle({self.climb: b"new"})
        with ZipFile(self.args.output) as z:
            self.assertEqual(z.read("sources.txt"),
                             b"navigation nav\nworld world\ncontrol base\nmk3/control/climb.py terrain\n")
            for path, data in self.base.items():
                expected = b"new" if path == self.climb else data
                self.assertEqual(z.read(path), expected)
                self.assertIn(f"{cb.digest(expected)}  {path}\n".encode(), z.read("SHA256SUMS"))

    def test_missing_or_unexpected_file(self):
        for terrain in ({}, {self.climb: b"new", "mk3/control/wbc.py": b"different"}):
            with self.assertRaisesRegex(ValueError, "climb.py"):
                self.bundle(terrain)
        self.args.control = None
        with self.assertRaisesRegex(ValueError, "explicit base"):
            self.bundle({self.climb: b"new"})


if __name__ == "__main__":
    unittest.main()
