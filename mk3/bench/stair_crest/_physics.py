"""Run inside the generated directory, in a fresh interpreter, without a rollout."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import roll
import ctl as c
import ctlb as b


class CrestPhysics(unittest.TestCase):
    def setUp(self):
        self.x = np.r_[0.0, 1.0 + 0.32 * np.arange(7)]
        self.h = 0.1286 * np.arange(8)
        self.s = np.zeros(19)
        self.m = np.zeros(114)
        self.radius = c.R - c.SINK

    def control(self):
        c.control(self.s, c.SEEDU, self.m, self.x, self.h, 7, 35.3, 0.002, np.zeros(4))

    def test_reversal_near_a_short_riser(self):
        # A reversal can satisfy the signed-speed filter before the wheels stop.
        # Short steps with stationary wheels must remain eligible.
        for span, rim_speed, accept in (
            (0.285, 0.036, False),
            (0.295, 0.002, True),
            (0.310, 0.036, True),
        ):
            with self.subTest(span=span, rim_speed=rim_speed):
                s, m = self.s, self.m
                edges = self.x.copy()
                m.fill(0)
                m[1], m[5], m[81], m[83], m[85], m[87] = 4, 0.15, 1, 0.1181, 5, 5.5
                m[96:99] = [0.32, 1.0, 0.1286]
                m[106] = 1.0
                s[0] = c.notch(self.x, self.h, 4)[0] - 0.32 + span
                s[2] = self.h[3] + self.radius
                s[3], s[6], s[7] = 0.005, 0.3, 0.5
                s[12:14] = [3.5, 3.0]
                s[16:18] = s[7] + rim_speed / self.radius
                self.control()
                self.assertEqual(m[81], 4 if accept else 1)
                if accept:
                    self.assertAlmostEqual(self.x[4] - self.x[3], span)
                else:
                    np.testing.assert_array_equal(self.x, edges)
                    self.assertAlmostEqual(m[83], 0.002)
                self.x = edges

    def test_rear_link_brake_needs_evidence_of_undercount(self):
        def pulse(span, joint_speed=3.0):
            return c._link_brake(
                -0.21, -0.413, 0.131, 0.122, 0.795, -1.225, -1.144,
                joint_speed, 0.566, 0.137, 0.002, span, 3, 17.0, 32.0,
            )

        # At step three the first two intervals nominally span 640 mm.
        self.assertEqual(pulse(0.640), 0.0)
        self.assertEqual(pulse(0.618, joint_speed=-3.0), 0.0)
        self.assertAlmostEqual(pulse(0.618), 57.21589429)

    def on_edge(self, angle, speed):
        self.m[:4] = [1, 7, 0, 0]
        self.m[5], self.m[6], self.m[14] = 2.0, 0.9, angle
        self.s[0] = self.x[7] + c.RN - c.RE * math.sin(angle)
        self.s[2] = self.h[7] - c.RN + c.RE * math.cos(angle)
        self.s[3], self.s[5] = speed * math.cos(angle), speed * math.sin(angle)
        self.s[6] = 0.6
        self.s[12:14] = [4.2, 3.36]

    def test_stall_uses_tangential_speed(self):
        angle = 0.435
        cut = c.STALL * 1.72 * (angle - 0.10)
        for speed, retreat in ((0.52, False), (0.45, True)):
            self.m.fill(0)
            self.on_edge(angle, speed)
            self.m[27] = 0.019
            self.assertLess(self.s[3], cut)
            self.assertEqual(speed < cut, retreat)
            self.control()
            self.assertEqual(bool(self.m[12]), retreat)

    def test_timeout_needs_kinetic_head(self):
        for speed, complete in ((0.10, False), (0.25, True)):
            self.m.fill(0)
            self.on_edge(0.08, speed)
            self.m[76] = self.s[3]
            self.control()
            self.assertEqual(self.m[1], 8 if complete else 7)

    def test_sharing_keeps_steering_and_front_pitch_balance(self):
        self.on_edge(0.15, 0.17)
        s, m = self.s, self.m
        s[7] = 0.8
        s[12:14] = [3.3, 2.8]
        m[65] = 0.17

        def command(target, slip):
            s[16:18] = s[7] + (m[65] + slip) / self.radius
            m[67] = target
            tau = np.array([-32.0, -34.0, 8.0, 0.0])
            b._share_pitch_brake(s, m, 7, self.x, self.h, tau)
            return tau

        rear = command(0.0, 0.0)
        np.testing.assert_allclose(rear, [-12, -14, 8, 20])
        both = command(3.2, 0.0)
        np.testing.assert_allclose(both - rear, [10, 10, -20, 0])
        np.testing.assert_allclose(command(3.2, 0.21), [-32, -34, 8, 0])

    def test_recovery_balances_vertical_support(self):
        self.on_edge(0.85, 0.0)
        s, m = self.s, self.m
        m[2], m[3], m[12], m[67] = 2, 2, 1, 3.1
        s[2], s[5], s[6] = self.h[6] + self.radius + 0.05, -0.35, 0.45
        signs = np.array([1.0, -1.0])
        angles = np.arcsin((self.h[[7, 5]] + c.TR - s[2] - signs * c.PX * np.sin(s[6])) / c.L)
        s[12:14] = c.STOW + signs * s[6] - angles
        jacobian = c.L * np.cos(angles)
        arms = signs * (jacobian + c.PX * np.cos(s[6]))

        def increment(front):
            before = np.array([4.0, -2.0, front, 30.0])
            tau = before.copy()
            b._cushion(s, m, 7, self.x, self.h, 35.3, tau)
            np.testing.assert_array_equal(tau[:2], before[:2])
            self.assertLessEqual(tau[2], 50.0)
            self.assertLessEqual(tau[3], 80.0)
            return (tau[2:] - before[2:]) / jacobian

        for front in (28.0, 49.0):
            load = increment(front)
            self.assertGreater(load.min(), 0.0)
            self.assertAlmostEqual(load @ arms, 0.0)
            if front == 28.0:
                self.assertAlmostEqual(load.sum(), 35.3 * 20 * 0.15)
            else:
                self.assertAlmostEqual(load[0] * jacobian[0], 1.0)
        for slot in (2, 3, 12, 67):
            saved = m[slot]
            m[slot] = 0.0
            np.testing.assert_array_equal(increment(28.0), [0, 0])
            m[slot] = saved
        s[2] = self.h[7] - c.RN + c.RE * math.cos(0.85)
        np.testing.assert_array_equal(increment(28.0), [0, 0])

    def test_loaded_principal_axes_and_reset(self):
        roll.M.MASS = roll.M.load_masses("mass_properties.json")
        flight = roll.Flight(0.1286, 0.320, n=7, jitter=0.005, seed=1337)
        self.assertAlmostEqual(flight.mass0, 35.5804)
        for load in (0.0, 2.0, 4.0, 0.0):
            flight.set(mass=flight.mass0 + load, load=load, zc=flight.zc0)
            flight.check()
            if load == 0.0:
                np.testing.assert_array_equal(flight.m.body_iquat, flight.qbase)


if __name__ == "__main__":
    unittest.main()
