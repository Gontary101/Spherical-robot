"""Run in a fresh interpreter to isolate the snapshot import path."""

import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from audit import verify_electrical
from snapshot import C7, PLANT, build, check, digest, inventory
from take import bootstrap


class Candidate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.home = Path(tmp.name) / "snapshot"
        c7 = inventory(C7)
        cls.sha = build(cls.home)
        if c7 != inventory(C7):
            raise RuntimeError("C7 inputs changed")
        cls.t, _ = bootstrap(cls.home)

    def test_isolated_plant(self):
        for k, expected in PLANT.items():
            self.assertEqual(digest(self.home / k), expected)
        with self.assertRaises(FileExistsError):
            build(self.home)
        with patch.dict(os.environ, GYRA_MK3_MASSES="alternate.json"):
            with self.assertRaisesRegex(ValueError, "external mass"):
                bootstrap(self.home)
        added = self.home / "control/other.py"
        added.touch()
        try:
            with self.assertRaisesRegex(ValueError, "changed"):
                check(self.home)
        finally:
            added.unlink()
        self.assertEqual(check(self.home), self.sha)

    def test_packet_excludes_fix_and_heading(self):
        from capture_filter import KEYS, RollingIMU, pack

        z = dict(t=0.0, R=np.eye(3), gyro=np.zeros(3), acc=[0.0, 0.0, 9.81], fix=np.array([0.0, 0.0]))
        z.update(dict.fromkeys(KEYS[10:], 0.0))
        sample = pack(z)
        z.update(R=Rotation.from_euler("z", 1.65).as_matrix(), fix=np.array([10.0, -9.0]))
        np.testing.assert_allclose(pack(z), sample, atol=1e-14)
        filt = RollingIMU()
        filt.step(sample)
        sample[0] += 0.010
        with self.assertRaisesRegex(ValueError, "sample age"):
            filt.step(sample)

    def test_registration(self):
        from getup_match import fit

        rng = np.random.default_rng(42)
        scene = rng.standard_normal((130, 3)) * [1.2, 0.9, 0.3] + [0.4, -0.1, 0.55]
        yaw = np.deg2rad(44)
        q = (scene - [0.015, -0.025, 0]) @ Rotation.from_euler("z", yaw).as_matrix()
        pose, report = fit(scene, q)
        self.assertTrue(report["accept"])
        np.testing.assert_allclose(pose, [0.015, -0.025, yaw], atol=1e-8)
        symmetric = np.vstack((scene, scene * [-1, -1, 1]))
        for p, q in ((scene, scene[:40]), (scene, scene * 0), (scene, scene + [0, 0, 20]), (symmetric, symmetric)):
            with self.subTest(n=len(q)):
                self.assertIsNone(fit(p, q)[0])

    def test_no_launch(self):
        from recovery_sensor import Driver, preflight

        prior = SimpleNamespace(k=30, STAND=25, view=True)
        with self.assertRaisesRegex(ValueError, "registered"):
            Driver(self.t.LL.LowLevel(), prior)
        with self.assertRaisesRegex(ValueError, "expire"):
            Driver(self.t.LL.LowLevel(), prior, [0.0, 0.0, 0.0], lag=100)
        frame = [np.empty((0, 3))] * 3
        for i, why in ((4, "rest"), (10, "rest"), (13, "stowed"), (16, "stowed"), (3, "sparse")):
            imu = np.zeros(17)
            imu[3] = imu[i] = 1.0
            with self.subTest(field=i):
                with self.assertRaisesRegex(ValueError, why):
                    preflight(prior, imu, frame, np.empty((0, 3)))

    def test_room_veto(self):
        from capture_filter import RollingIMU

        imu = np.zeros(17)
        imu[1:4] = Rotation.from_euler("x", 100, degrees=True).as_matrix()[2]
        imu[7:10] = 9.81 * imu[1:4]
        for room, stale, blocked, authorized in (
            (None, False, True, False),
            (0.1, False, True, False),
            (2.0, True, True, False),
            (2.0, False, False, True),
        ):
            with self.subTest(room=room, stale=stale):
                c = self.t.LL.LowLevel()
                if room is not None:
                    c.rooms = np.full(16, room)
                    if stale:
                        c._age_rooms = c.STALE
                s = RollingIMU().step(imu)
                c.step(s, 0.0, 0.0, 0.002, None, hold=True)
                self.assertEqual(c.mode, "getup")
                self.assertEqual(bool(c.blocked), blocked)
                self.assertEqual(bool(getattr(c.get, "lift_sign", 0)), authorized)

    def test_electrical_replay(self):
        # Even with no load a mismatched applied moment or bus reading invalidates the run.
        commands = np.zeros((2, 5))
        motors = np.zeros((2, 14))
        motors[:, 12] = self.t.model.S.VBUS
        verify_electrical(self.t, motors, commands)
        for k in (4, 8, 12, 13):
            bad = motors.copy()
            bad[1, k] += 0.001
            with self.assertRaisesRegex(ValueError, "bus or output"):
                verify_electrical(self.t, bad, commands)


if __name__ == "__main__":
    unittest.main()
