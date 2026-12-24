"""Known answers for the experimental stair take. These tests run without the large campus."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from audit import longest, surface
from prepare import MK3, activate, install, sha, stair_transfer


class StairTake(unittest.TestCase):
    def test_support_and_expanded_memory(self):
        with tempfile.TemporaryDirectory() as tmp:
            dst = Path(tmp) / "candidate"
            d = install(dst, None, None, 110)
            self.assertEqual(sha(d / "ctl.py"), stair_transfer.TRIAL)
            self.assertEqual(sha(d / "ctlb.py"), stair_transfer.SUPPORT)
            self.assertEqual(sha(d / "mk3/sim/model.py"), sha(MK3 / "sim/model.py"))
            self.assertEqual(
                sha(d / "stairs.py"), sha(stair_transfer.FROZEN / "stairs.py")
            )
            self.assertNotIn(".51*.12", (d / "roll.py").read_text())
            custom = Path(tmp) / "custom"
            ctl = Path(tmp) / "ctl.py"
            ctl.write_text(
                (d / "ctl.py").read_text() + "\ndef increment(mem):\n    mem[113]+=1\n"
            )
            with self.assertRaisesRegex(ValueError, "increase"):
                install(Path(tmp) / "short", ctl, d / "ctlb.py", 110)
            updated = install(custom, ctl, d / "ctlb.py", 114)
            self.assertEqual(
                json.loads((custom / "manifest.json").read_text())["mem"], 114
            )
            for name in ("stairs.py", "roll.py"):
                text = (updated / name).read_text()
                self.assertIn("np.zeros(114)", text)
                self.assertIn("mem[96:110]", text)
            (updated / "grip.py").write_text("# stale")
            with self.assertRaisesRegex(ValueError, "changed pilot"):
                activate(custom)

    def test_no_partial_controller(self):
        with tempfile.TemporaryDirectory() as tmp, self.assertRaises(ValueError):
            install(Path(tmp) / "candidate", Path("ctl.py"), None, 114)

    def test_timing(self):
        self.assertAlmostEqual(longest([1, 1, 1, 0, 1, 1]), 0.006)
        self.assertAlmostEqual(longest([0, 0]), 0.0)
        self.assertAlmostEqual(longest([1, 0, 1, 1, 1, 1]), 0.008)

    def test_contact_half_depth(self):
        radius = 0.009
        n = np.array([-(2**-0.5), 0.0, 2**-0.5])
        geom = {"type": "cylinder", "size": [radius, 1.9], "pos": [0.009, 0.0, -0.009]}
        wall = np.asarray(geom["pos"]) + n * radius
        depth = -0.004
        centre = wall + n * depth / 2
        expected = centre - n * depth / 2
        self.assertAlmostEqual(surface(expected[None], geom)[0], 0.0)
        self.assertAlmostEqual(surface(centre[None], geom)[0], -0.002)
        box = {"type": "box", "size": [0.2, 1.9, 0.05], "pos": [1.0, 0.0, -0.05]}
        np.testing.assert_allclose(
            surface(
                np.array([[0.9, 0, 0.001], [1.0, 0.0, -0.003], [1.0, 0.0, 0.0]]), box
            ),
            [0.001, -0.003, 0.0],
            atol=1.0e-12,
        )


if __name__ == "__main__":
    unittest.main()
