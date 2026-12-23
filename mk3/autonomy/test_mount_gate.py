"""Navigation may consume a calibrated scan only once the filter releases it."""
import unittest

import numpy as np

from stack import LIDAR_Z, calibrated_packet


class MountGate(unittest.TestCase):
    def setUp(self):
        self.raw = np.array([[0, 0, LIDAR_Z], [0, 1, LIDAR_Z], [1, 0, LIDAR_Z + 1]])
        self.packet = dict(lidar=self.raw.copy(), mount=[[1, 0, 0], [0, 0, -1], [0, 1, 0]],
                           depth=np.zeros((1, 2)), pos=np.ones(3))

    def test_wait_for_both_rotation_and_release(self):
        for p in (self.packet, dict(self.packet, mount_ok=False), dict(self.packet, mount_ok=True, mount=None)):
            self.assertIs(calibrated_packet(p), p)
            np.testing.assert_array_equal(p["lidar"], self.raw)

    def test_repeated_reads_of_raw_packet_and_optical_centre(self):
        p = dict(self.packet, mount_ok=True)
        for _ in range(2):
            q = calibrated_packet(p)
            np.testing.assert_allclose(q["lidar"], [[0, 0, LIDAR_Z], [0, 0, LIDAR_Z + 1], [1, -1, LIDAR_Z]])
            np.testing.assert_array_equal(p["lidar"], self.raw)
            for key in ("pos", "depth", "mount"):
                self.assertIs(q[key], p[key])


if __name__ == "__main__":
    unittest.main()
