"""Small checks for the isolated rolling experiment."""

import tempfile
import unittest
from pathlib import Path

import numpy as np
from audit import electrical
from scipy.spatial.transform import Rotation
from sensitivity import bounds
from take import drive, snapshot


class Rolling(unittest.TestCase):
    def test_schedule(self):
        for t, expected in [
            (5.0, 0.0),
            (drive.CRUISE, 2.0),
            (drive.SLOW, 2.0),
            (drive.STOP, 0.0),
        ]:
            v, a = drive.profile(t)
            self.assertAlmostEqual(v, expected)
            self.assertAlmostEqual(a, 0.0)
        for t in (6.0, 7.0, 30.0, 34.0, 35.0, 38.0, 43.0, 46.0):
            a = drive.profile(t)[1]
            derivative = (
                drive.profile(t + 1e-6)[0] - drive.profile(t - 1e-6)[0]
            ) / 2e-6
            self.assertAlmostEqual(a, derivative, places=6)

    def test_observations(self):
        z = {
            "t": 0.0,
            "gyro": np.zeros(3),
            "acc": [0.0, 0.0, 9.81],
            "fix": None,
            "R": np.eye(3),
        }
        z.update(dict.fromkeys(drive.FIELDS[10:], 0.0))
        sample = drive.packet(z)
        z.update(
            fix=(1.0, [10.0, -5.0, 3.0], 1.0),
            R=Rotation.from_euler("z", 1.3).as_matrix(),
        )
        np.testing.assert_allclose(drive.packet(z), sample, rtol=0, atol=1e-14)
        control = drive.Driver()
        sample[0] = -0.013
        with self.assertRaisesRegex(ValueError, "stale"):
            control.step(sample)
        sample[0] = np.nan
        with self.assertRaisesRegex(ValueError, "invalid"):
            control.step(sample)

    def test_bounds(self):
        m = bounds()
        self.assertLess(m["trim_mps2"][0], -drive.BRAKE)
        self.assertGreater(m["trim_mps2"][1], drive.ACC)
        self.assertGreater(m["remaining_force_N"][1], 1.0)
        with self.assertRaisesRegex(ValueError, "outside"):
            drive.Driver().drive.trim(2.0, m["trim_mps2"][1] + 0.01)

    def test_snapshot(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp) / "candidate"
            snapshot(directory, True)
            snapshot(directory)
            (directory / "control/free_roll.py").write_text("")
            with self.assertRaisesRegex(ValueError, "changed"):
                snapshot(directory)

    def test_limit_moments(self):
        from envelope import MIN_MOMENT, Limits
        from reserve import limits

        check = Limits(drive.Driver().drive)
        for side in (-1, 1):
            for pitch in np.radians([-0.35, 0.35, -1.55, 1.55]):
                bound = check.capacity(pitch, side, 2.0)
                margin = check.margin(pitch, side * bound, 2.0)
                self.assertAlmostEqual(margin[int(side > 0)], MIN_MOMENT, places=10)
        empty = limits("empty")
        heavy = limits("heavy", 4.0)
        self.assertAlmostEqual(empty["drive"]["nominal_N"], 1.649, places=3)
        self.assertGreater(empty["drive"]["trial_N"], empty["drive"]["nominal_N"])
        self.assertLess(heavy["drive"]["trial_N"], 0.0)

    def test_pitch_feedback(self):
        from envelope import Governor

        controller = drive.Driver()
        pilot = Governor(controller.drive)
        pilot.a, pilot.v = 0.091, 1.0
        pilot.update(20.0, {"swing": 0.03, "pitch_rate": 0.0, "v": 1.0})
        adverse = pilot.a
        pilot.a, pilot.v = 0.091, 1.0
        pilot.update(20.0, {"swing": -0.03, "pitch_rate": 0.0, "v": 1.0})
        self.assertLess(adverse, pilot.a)
        self.assertAlmostEqual(pilot.a, 0.091)

    def test_electrical(self):
        data = {
            k: np.zeros((2, 4)) for k in ("applied", "command", "post_speed", "checks")
        }
        data["velocity"] = np.zeros((2, 10))
        self.assertEqual(electrical(data)["energy_J"], 0.0)
        data["command"][1, 0] = 1.0
        with self.assertRaisesRegex(ValueError, "C7"):
            electrical(data)


if __name__ == "__main__":
    unittest.main()
