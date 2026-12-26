"""Battery load-path regressions. These tests are independent of qualification."""
import math
import unittest

import numpy as np

import body as B
import calc_modules as m


class Battery(unittest.TestCase):
    def test_components(self):
        # Stress order in calc_drop.strain is xx, yy, zz, xy, yz, zx.
        s = np.array([3., 7., -4., 5., 12., 0.])[:, None, None]
        n, t = m.traction(s, np.array([[0., 1., 0.]]))
        np.testing.assert_allclose(n, 7.)
        np.testing.assert_allclose(t, 13.)
        direction = np.array([1., 0., -1.])/math.sqrt(2.)
        v = np.array([[3., 5., 0.], [5., 7., 12.], [0., 12., -4.]]) @ direction
        n, t = m.traction(s, direction[None])
        np.testing.assert_allclose(n, v @ direction)
        np.testing.assert_allclose(t, np.linalg.norm(np.cross(direction, v)))

    def test_annular_contact(self):
        f = np.array([[150., 0., 0., 0.], [-100., -500., 0., 0.], [0., 0., 0., 0.]])
        moment = np.diag([1406.25, 421.875, 0.])[:, [2, 0, 1, 2]]
        slip, lift, press = m.lug_support(f, moment, B.PACK_PRE_MAX)
        np.testing.assert_allclose(slip, [1100., 1500., 1000., 0.], atol=1.e-5)
        np.testing.assert_allclose(lift, [100., 1500., 0., 0.])
        np.testing.assert_allclose(press, (B.PACK_PRE_MAX + lift)/(math.pi*(4.5**2-2.25**2)))

    def test_combined_slip(self):
        f = np.array([[150.], [-100.], [0.]])
        moment = np.array([[500.], [300.], [0.]])
        load, _, _ = m.lug_support(f, moment, B.PACK_PRE_MAX)
        self.assertGreater(load[0], 1100.)
        np.testing.assert_allclose(m.lug_support(2*f, 2*moment, B.PACK_PRE_MAX)[0], 2*load)

    def test_measured_preload_required(self):
        # Rounded reaction from a 7 mm component run. The old 2.9 kN
        # retained condition must still fail with the original 1.15 factor.
        f = np.array([[-156.42], [-369.45], [136.46]])
        moment = np.array([[-2139.82], [298.53], [-1262.79]])
        slip, _, _ = m.lug_support(f, moment, B.PACK_PRE_MAX)
        self.assertGreater(1.15 * slip[0], 2900.)
        self.assertLessEqual(1.15 * slip[0], B.PACK_PRE_MIN)
        self.assertIn("calibration only", B.pack_clamp_note())

    def test_room_vector(self):
        v = np.arange(0., 185., 5.)
        for r in (160., 212., 230., 242.):
            np.testing.assert_array_equal(m.interp2(m.ROOM, r, v), [m.interp2(m.ROOM, r, a) for a in v])


if __name__ == "__main__":
    unittest.main()
