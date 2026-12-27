"""Integrity, continuity and distance of the isolated service brake."""
import hashlib
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

import brake
import rolling


@unittest.skipUnless(os.environ.get("GYRA_GUIDED_MK3") and os.environ.get("GYRA_CAD_TABLE"),
                     "requires the original guided sources and b30959c CAD mass export")
class Brake(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        src = Path(os.environ["GYRA_GUIDED_MK3"]).resolve()
        masses = Path(os.environ["GYRA_CAD_TABLE"]).resolve()
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        base = Path(tmp.name)
        cls.trial, cls.control = base / "trial", base / "control"
        rolling.build(src, masses, cls.control)
        brake.build(src, masses, cls.trial)
        cls.folder = cls.trial / "bench/rolling"
        cls.driver = Path("bench/rolling/control/rolling_driver.py")
        old = sys.path.copy()
        cls.addClassCleanup(setattr, sys, "path", old)
        sys.path.insert(0, str(cls.folder))
        import take

        original = importlib.util.spec_from_file_location("original", cls.control / cls.driver)
        cls.original = importlib.util.module_from_spec(original)
        original.loader.exec_module(cls.original)
        cls.tried = take.drive
        cls.take = take

    def test_driver_only(self):
        for path, digest in self.take.sources().items():
            reference = hashlib.sha256((self.control / path).read_bytes()).hexdigest()
            if Path(path) == self.driver:
                self.assertEqual(digest, brake.DRIVER)
                self.assertEqual(reference, rolling.DRIVER)
            else:
                self.assertEqual(digest, reference)
        for name in ("tests.py", "audit.py", "clearance.py", "shot.json", "compare.py", "reserve.py"):
            self.assertEqual((self.folder / name).read_bytes(), (self.control / "bench/rolling" / name).read_bytes())
        upper = (self.control / self.driver).read_text().split("class Driver:")[1]
        lower = (self.trial / self.driver).read_text().split("class Driver:")[1]
        self.assertEqual(upper, lower)
        self.assertEqual(self.original.BRAKE, self.tried.BRAKE)

    def test_reject_substitution(self):
        snapshot = self.trial / "candidate"
        self.take.snapshot(snapshot, True)
        (snapshot / "control/rolling_driver.py").write_bytes((self.control / self.driver).read_bytes())
        with self.assertRaisesRegex(ValueError, "changed candidate file control/rolling_driver.py"):
            self.take.snapshot(snapshot)

    def test_profile(self):
        d = self.tried
        for i in range(round(d.SLOW / d.DT) + 1):
            t = i*d.DT
            self.assertEqual(self.original.profile(t), d.profile(t))
        for t in (d.SLOW, d.SLOW+d.RISE, d.STOP-d.RELEASE, d.STOP):
            for side in (-1, 1):
                np.testing.assert_allclose(d.profile(t), d.profile(t+side*1e-8), rtol=0, atol=1e-8)
        self.assertEqual(d.profile(d.STOP), (0., 0.))
        t = np.linspace(d.SLOW, d.STOP, 20001)
        v, a = np.array([d.profile(s) for s in t]).T
        self.assertTrue(np.all(np.diff(v) <= 0.) and a.min() >= -d.BRAKE and a.max() <= 0)
        self.assertAlmostEqual(np.max(abs(np.diff(a)/np.diff(t))), d.BRAKE/d.RISE, places=8)
        self.assertAlmostEqual(np.trapezoid(a, t), -d.SPEED, places=7)
        exact = d.SPEED**2/(2*d.BRAKE) + d.SPEED*d.RISE/2 + d.BRAKE*(d.RELEASE**2-d.RISE**2)/24
        self.assertAlmostEqual(np.trapezoid(v, t), exact, places=7)
        self.assertLess(exact, self.original.SPEED*(self.original.STOP-self.original.SLOW)/2)


if __name__ == "__main__":
    unittest.main()
