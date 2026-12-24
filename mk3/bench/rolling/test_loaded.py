"""Sensor-only behavior of the optional single-stop controller."""

import math
import unittest
from types import SimpleNamespace

import numpy as np
from loaded import CUT, DT, LEAK, Brake, R, drive, experimental_driver, forecast


def regulator():
    return SimpleNamespace(
        friction=np.array([1.0, 1.0, 0.8, 0.8]),
        distance_error=1.0,
        step=lambda *_: np.array([3.0, 3.0, 4.0, -4.0]),
    )


def packet(v):
    return {"wl": v / R - 0.1, "wr": v / R - 0.1, "pitch_rate": 0.1}


class TestBrake(unittest.TestCase):
    def test_idle_acceleration_and_undertracking(self):
        for error in (-0.08, 0.0, 0.019):
            pilot = Brake(regulator())
            for v, a in [
                (0.0, 0.0),
                (0.3, 0.08),
                (2.0, 0.0),
                (1.0, -drive.BRAKE),
                (0.5, -drive.BRAKE),
                (0.38, -drive.BRAKE),
                (0.0, 0.0),
            ]:
                np.testing.assert_array_equal(
                    pilot.step(packet(v + error), v, a, 0.0), [3.0, 3.0, 4.0, -4.0]
                )
            self.assertFalse(pilot.active)
            self.assertAlmostEqual(pilot.area / pilot.duration, error)
            self.assertEqual(pilot.regulator.distance_error, 1.0)

    def test_gate_and_friction(self):
        pilot = Brake(regulator())
        for v in (1.0, CUT):
            np.testing.assert_array_equal(
                pilot.step(packet(v + 0.03), v, -drive.BRAKE, 0.0),
                [3.0, 3.0, 4.0, -4.0],
            )
            self.assertFalse(pilot.active)
        x = pilot.step(packet(0.02), 0.0, 0.0, 0.0)
        self.assertTrue(pilot.active)
        self.assertAlmostEqual(pilot.regulator.distance_error, math.exp(-LEAK * DT))
        self.assertAlmostEqual(x[0], 3.0 - math.tanh(packet(0.02)["wl"] / 0.2))
        np.testing.assert_array_equal(x[2:], [4.0, -4.0])
        pred = pilot.forecast
        pilot.step(packet(-0.5), 0.0, 0.0, 0.0)
        self.assertEqual(pred, pilot.forecast)

    def test_forecast(self):
        t = drive.STOP - (CUT / drive.BRAKE + 1.0)
        self.assertAlmostEqual(drive.profile(t)[0], CUT)
        samples = np.linspace(t, drive.STOP, 10001)
        integral = np.trapezoid([drive.profile(x)[0] for x in samples], samples)
        self.assertAlmostEqual(forecast(0.0, 0.0), integral, places=7)

    def test_isolation(self):
        original = drive.Driver
        pilot = experimental_driver()
        self.assertIsInstance(pilot.drive, Brake)
        self.assertIs(drive.Driver, original)
        self.assertNotIsInstance(drive.Driver().drive, Brake)


if __name__ == "__main__":
    unittest.main()
