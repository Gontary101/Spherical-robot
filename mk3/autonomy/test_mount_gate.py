"""Navigation may consume a calibrated scan only once the filter releases it."""
import unittest

import numpy as np

from stack import Autonomy, LIDAR_Z, calibrated_packet


class MountGate(unittest.TestCase):
    def setUp(self):
        self.raw = np.array([[0, 0, LIDAR_Z], [0, 1, LIDAR_Z], [1, 0, LIDAR_Z + 1]])
        self.packet = dict(lidar=self.raw.copy(), mount=[[1, 0, 0], [0, 0, -1], [0, 1, 0]],
                           depth=np.zeros((1, 2)), pos=np.ones(3))

    def test_wait_for_both_rotation_and_release(self):
        for p in (self.packet, dict(self.packet, mount_ok=False), dict(self.packet, mount_ok=True, mount=None)):
            self.assertIs(calibrated_packet(p), p)
            np.testing.assert_array_equal(p["lidar"], self.raw)

    def test_suspect_mount_overrides_backoff_and_holds_before_first_map(self):
        nav = Autonomy()
        expected = nav.cmd.copy()
        for i in range(3):
            nav.map = object() if i else None
            nav.k = 500
            nav.local.rate = .1
            nav.cmd.update(v=1.1, w=.4, hold=False, request="climb", arms_free=True)
            nav.back = dict(t=0., p=np.ones(2), v=-.45, w=-.6)
            nav.way_out = object()
            packet = dict(self.packet, t=i/10., yaw=0., R=np.eye(3), mast_suspect=True, lost=bool(i))
            self.assertEqual(nav.step(packet), expected)
            self.assertTrue(nav.adrift)
            self.assertIn("LiDAR", nav.explain()["why"])

    def test_repeated_reads_of_raw_packet_and_optical_centre(self):
        p = dict(self.packet, mount_ok=True)
        for _ in range(2):
            q = calibrated_packet(p)
            np.testing.assert_allclose(q["lidar"], [[0, 0, LIDAR_Z], [0, 0, LIDAR_Z + 1], [1, -1, LIDAR_Z]])
            np.testing.assert_array_equal(p["lidar"], self.raw)
            self.assertTrue(q["mount_applied"])
            self.assertIs(calibrated_packet(q), q)
            for key in ("pos", "depth", "mount"):
                self.assertIs(q[key], p[key])


if __name__ == "__main__":
    unittest.main()
