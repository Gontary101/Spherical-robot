"""Small geometry and lens tests for the rolling camera analysis."""

import json
import unittest
from pathlib import Path

import numpy as np
from cinema import at_keys, optics, proposal
from scipy.spatial.transform import Rotation


class TestCinema(unittest.TestCase):
    def test_factory_keeps_the_unloaded_take(self):
        F = proposal()
        original = json.loads(Path(__file__).with_name("shot.json").read_text())
        self.assertEqual(F["shots"][0].pop("camera")["shutter"], 0.3)
        original["shots"][0].pop("camera")
        self.assertEqual(F, original)

    def test_motion_blur_interpolation(self):
        # Blender keys from frame -1, twice per frame. A sign flip must not become a 180 degree jump.
        k = np.arange(-2, 5) / 2
        x = np.column_stack([k, k * 2, np.ones_like(k)])
        q = Rotation.from_euler("z", k[:, None] * 30, degrees=True).as_quat()
        q[::2] *= -1
        t = np.array([-0.25, 0.0, 0.25, 1.0])
        p, u = at_keys(x, q, t, 2)
        np.testing.assert_allclose(p[:, 0], t, atol=1.0e-12)
        np.testing.assert_allclose(p[:, 1], 2 * t, atol=1.0e-12)
        np.testing.assert_allclose(np.linalg.norm(u, axis=1), 1.0, atol=1.0e-12)
        np.testing.assert_allclose(
            Rotation.from_quat(u).as_euler("xyz", degrees=True)[:, 2],
            30 * t,
            atol=1.0e-10,
        )

    def test_camera_and_robot_key_spacing(self):
        for factor in (2, 4):
            k = np.arange(-factor, 3 * factor + 1) / factor
            x = np.column_stack([k, np.zeros_like(k), np.ones_like(k)])
            q = np.tile([1.0, 0.0, 0.0, 0.0], (len(k), 1))
            t = np.array([-0.15, 0.0, 0.15, 1.85, 2.0, 2.15])
            p, _ = at_keys(x, q, t, factor)
            np.testing.assert_allclose(p[:, 0], t, atol=1.0e-12)

    def test_focus_plane_and_aperture(self):
        self.assertEqual(optics(35, 4.0, 2.0, 2.0, 1920), 0.0)
        x = optics(35, 4.0, 2.0, 1.5, 1920)
        self.assertGreater(x, 0.0)
        self.assertAlmostEqual(x, 2 * optics(35, 8.0, 2.0, 1.5, 1920))
        self.assertAlmostEqual(x, 2 * optics(35, 4.0, 2.0, 1.5, 960))


if __name__ == "__main__":
    unittest.main()
