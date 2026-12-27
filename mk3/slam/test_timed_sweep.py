"""Sensor geometry and innovation tests. Run in mk3/slam with unittest."""
from dataclasses import replace
from unittest.mock import patch
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from lio import LIO, skew
from timed_sweep import MastWatch, SweepMotion, common_slope, ray_frame, sample_mask, tilt_innovation


class Projection(unittest.TestCase):
    def setUp(self):
        self.imu = np.array([.032, -.021, -.0815])
        self.eye = np.array([.013, .021, .376])
        self.v = np.array([.52, -.21, .021])
        self.omega = np.array([.13, -.15, 1.24])
        self.R0 = Rotation.from_euler('xyz', [15, 12, 24], degrees=True).as_matrix()
        self.start = np.array([2., 4., -1.])
        self.C = Rotation.from_euler('zyx', [2, -3, 10], degrees=True).as_matrix()
        t = np.linspace(0, .1, 21)
        x, q = self.poses(t)
        self.motion = SweepMotion(t, x, q, x[-1], q[-1])

    def poses(self, t):
        x = self.start + t[:, None] * self.v
        return x, self.R0 @ Rotation.from_rotvec(t[:, None] * self.omega).as_matrix()

    def test_fixed_target_translating_and_turning_observer(self):
        m = self.motion
        s = np.array([0., .1, .0031, .005, .005, .0912, .06])
        x, R = self.poses(s)
        world = np.array([5.1, 3.2, 1.4])
        actual = np.einsum('nji,nj->ni', R, world-x) + self.imu
        nominal = (actual-self.eye) @ self.C + self.eye
        received = nominal.copy()
        goal = (world-m.p) @ m.R + self.imu
        y = m.project(nominal, s, self.imu, self.eye, self.C)
        np.testing.assert_allclose(y, np.broadcast_to(goal, nominal.shape), atol=2e-12, rtol=0.)
        np.testing.assert_array_equal(nominal, received)
        wrong = m.project(nominal, s, self.imu, self.eye, np.eye(3))
        wrong = (wrong-self.eye) @ self.C.T + self.eye
        self.assertGreater(np.linalg.norm(wrong[0]-goal), .01)
        np.testing.assert_allclose(wrong[1], goal, atol=2e-12, rtol=0.)

    def test_stationary_body_and_optical_centre(self):
        t = np.array([1., 1.1])
        q = np.tile(np.eye(3), (2, 1, 1))
        m = SweepMotion(t, np.zeros((2, 3)), q, np.zeros(3), q[0])
        x = np.array([self.eye, self.eye+[1, 2, 3]])
        y = m.project(x, t, self.imu, self.eye, self.C)
        np.testing.assert_allclose(y[0], self.eye, atol=1e-12)
        np.testing.assert_allclose(y[1], self.eye+self.C @ [1, 2, 3], atol=1e-12)
        self.assertEqual(m.project(x[:0], t[:0], self.imu, self.eye, self.C).shape, (0, 3))

    def test_refuse_extrapolation_and_broken_clocks(self):
        for s in (np.array([.10001]), np.array([-.002]), np.array([np.nan]), np.array([0, .1]),
                  np.zeros((1, 1)), np.array(0.)):
            with self.assertRaises(ValueError):
                self.motion.project(np.zeros((1, 3)), s, self.imu, self.eye, self.C)
        for t in (np.zeros(21), np.r_[np.arange(20), np.inf], np.arange(22.)):
            with self.assertRaises(ValueError):
                replace(self.motion, t=t).project(np.zeros((1, 3)), np.array([0]), self.imu, self.eye, self.C)

    def test_each_quaternion_has_its_own_norm(self):
        rng = np.random.default_rng(16)
        q = rng.normal(size=(90, 4))*rng.uniform(.1, 2., (90, 1))
        ref = Rotation.from_quat(q[:, [1, 2, 3, 0]]).as_matrix()
        np.testing.assert_allclose(ray_frame(q), ref, atol=4e-15, rtol=0)
        np.testing.assert_allclose(ray_frame(-q), ref, atol=4e-15, rtol=0)
        for a in (np.zeros((1, 4)), np.ones((2, 3)), [[0, 1, 0, np.inf]]):
            with self.assertRaises(ValueError):
                ray_frame(a)

    def test_thinning_precedes_dropouts(self):
        n = 20_000
        mask = sample_mask(n, 6_000)
        self.assertEqual(mask.dtype, np.bool_)
        self.assertEqual(int(mask.sum()), 6_000)
        self.assertEqual(set(np.diff(np.flatnonzero(mask))), {3, 4})
        np.testing.assert_array_equal(mask.reshape(20, -1).sum(axis=1), np.full(20, 300))
        ids = np.arange(n)
        ok = (ids % 7 != 0) & (ids % 11 != 3)
        np.testing.assert_array_equal(ids[ok][mask[ok]], ids[mask & ok])
        np.testing.assert_array_equal(sample_mask(5, 5), np.ones(5, bool))
        for args in ((2, 0), (1, 2), (0, 0), (20, 4.5)):
            with self.assertRaises(ValueError):
                sample_mask(*args)

    def test_short_scan_cannot_reuse_previous_geometry(self):
        f = LIO()
        f.cloud = np.array([[1., 2., 3.]])
        imu = np.zeros((20, 7))
        imu[:, 0] = np.arange(1, 21)/200.
        imu[:, 6] = 9.81
        f(np.empty((0, 3)), np.empty(0), imu, save_motion=True)
        self.assertIsNone(f.cloud)
        self.assertIsNone(f.innovation)
        self.assertIsNotNone(f.sweep_motion)
        self.assertAlmostEqual(f.t, .1)
        imu[:, 0] += .1
        f(None, None, imu)
        self.assertIsNone(f.sweep_motion)
        self.assertIsNone(f.cloud)


class Innovation(unittest.TestCase):
    def setUp(self):
        r = np.random.default_rng(2026)
        S = r.normal(size=(6, 6))
        self.V = (S @ S.T + np.eye(6)) * 1e-6
        self.A = np.vstack([np.eye(3), skew(np.array([.003, .005, .4575]))])[:, :2]

    def test_likelihood_ratio_and_axis_choice(self):
        z = np.array([.0021, -.014, .001, -.003, .012, .008])
        d, s, chi, total = tilt_innovation(z, self.V, self.A)
        y = z-self.A@d
        self.assertAlmostEqual(chi, total - y@np.linalg.solve(self.V,y), places=11)
        self.assertGreater(s[1], 0.)
        B = np.array([[0., 1.], [-1., 0.]])
        d2, s2, chi2, total2 = tilt_innovation(z, self.V, self.A@B)
        np.testing.assert_allclose(B@d2, d, atol=1.e-13)
        np.testing.assert_allclose(s2, s, atol=1.e-12)
        self.assertAlmostEqual(chi2, chi, places=11)
        self.assertAlmostEqual(total2, total, places=11)

    def test_translation_outside_the_tilt_subspace(self):
        z = self.V @ np.r_[0., 0., 0., 0., 0., 20.]
        # Remove the components represented by tilt in the whitened metric.
        d, _, _, _ = tilt_innovation(z, self.V, self.A)
        _, _, chi, total = tilt_innovation(1e4*(z-self.A@d), self.V, self.A)
        self.assertLess(chi, 1e-20)
        self.assertGreater(total, 1.)

    def test_weak_dimension_and_malformed_input(self):
        singular = np.column_stack((self.A[:,0],self.A[:,0]))
        with self.assertRaises(ValueError):
            tilt_innovation(np.zeros(6), self.V, singular)
        with self.assertRaises(ValueError):
            tilt_innovation(np.zeros(6), self.V, self.A[:5])
        with self.assertRaises(ValueError):
            tilt_innovation(np.ones(6)*np.nan, self.V, self.A)

    def test_common_height_is_the_maximum_over_shared_directions(self):
        tilt = np.radians([.4, -.2])
        self.assertAlmostEqual(common_slope(tilt, tilt), np.sin(np.linalg.norm(tilt)))
        self.assertAlmostEqual(common_slope(tilt, -tilt), 0.)
        self.assertAlmostEqual(common_slope(tilt, [0., 0.]), 0.)
        a = np.linspace(0, 2*np.pi, 65536, endpoint=False)
        rays = np.column_stack((np.cos(a), np.sin(a), a*0.))
        for x, y in (([.2, -.3], [.1, -.4]), ([0., .1], [.25, -.1]), ([.05, .02], [.1, .1])):
            h = [Rotation.from_rotvec([*d, 0.]).apply(rays)[:, 2] for d in (x, y)]
            m = np.minimum(*h).max()
            self.assertGreaterEqual(common_slope(x, y), m - 1e-14)
            self.assertLess(common_slope(x, y)-m, 2.e-5)
        with self.assertRaises(ValueError):
            common_slope([np.nan, 0.], tilt)

    def test_persistent_guard_requires_two_resolved_consecutive_scans(self):
        watch = MastWatch(distance=3., height=.015)
        V = np.eye(6)/250**2
        A = np.eye(6)[:, :2]
        def packet(x, share=.8, V=V):
            return A @ np.radians([x, 0.]), V, A, share
        watch.observe(0., packet(.5), True)
        watch.observe(.1, packet(-.5), True)
        self.assertEqual(watch.geometry[-1][3], 0.)
        watch.observe(.2, packet(-.5, share=.2), True)
        watch.observe(.3, packet(-.5), True)
        watch.observe(.4, packet(-.5, V=V*10), True)
        self.assertEqual(watch.geometry[-1][1], 0)
        watch.observe(.5, packet(-.5), True)
        watch.observe(.6, None, True)
        watch.observe(.7, packet(-.5), True)
        watch.observe(.9, packet(-.5), True)
        self.assertIsNone(watch.tripped)
        watch.observe(1., packet(-.35), True)
        self.assertAlmostEqual(watch.geometry[-1][3], 3*np.sin(np.radians(.35)))
        self.assertLess(max(v[7] for v in watch.rows), watch.limit)
        self.assertEqual(watch.tripped, 1.)
        self.assertEqual(watch.reason, 'height')
        watch.observe(1.1, packet(0.), True)
        watch.observe(1.2, packet(4.), True)
        self.assertEqual((watch.tripped, watch.reason), (1., 'height'))
        for distance, height in ((3., 0.), (None, .015), (3., np.inf), (.01, .01)):
            with self.assertRaises(ValueError):
                MastWatch(distance=distance, height=height)

    def test_gate_overlap_and_latched_disagreement(self):
        m = MastWatch()
        d = np.radians([.1, -1.])
        z = self.A@d
        m.observe(0., None, False)
        m.observe(.1, (z, self.V, self.A, 1.), False)
        m.observe(.2, (z, self.V, self.A, .1), True)
        self.assertIsNone(m.tripped)
        m.observe(.3, (z, self.V, self.A, .9), True)
        m.observe(.4, (np.zeros_like(z), self.V, self.A, .9), True)
        self.assertEqual(m.tripped, .3)
        np.testing.assert_allclose(m.rows[2][3:5], [.1, -1.], atol=1.e-12)
        self.assertEqual(m.rows[-1][-1], 1)


class Integration(unittest.TestCase):
    def test_one_scanner_startup_drop_and_recovery(self):
        from together import Together, play
        P = play.Play('daily_round', True, 6)
        with self.assertRaises(ValueError):
            Together(P, False, 6, shared=True)
        with self.assertRaises(ValueError):
            Together(P, True, 6, watch_mast=True)
        with self.assertRaises(ValueError):
            Together(P, True, 6, shared=True, edge_watch=3.)
        with self.assertRaises(ValueError):
            Together(P, True, 6, shared=True, edge_watch=26., watch_mast=True)
        W = Together(P, True, 6, shared=True, mount=[.45, -.30, 0.])
        with patch.object(P.sim, 'lidar', side_effect=AssertionError('second scanner')):
            P.run(.1)
            early, keep = W.result()
            self.assertEqual(early['keyframes'], 0)
            for k in ('filter_ms', 'off_median', 'off_max', 'end_off', 'end_off_without_loops', 'closed_at_a_true_wall'):
                self.assertIsNone(early[k])
            self.assertEqual(keep['occ'].shape, (0, 0))
            P.run(.2)
            self.assertEqual(len(W.S.stats), 1)
            self.assertGreater(len(P.scan), 0)
            np.testing.assert_allclose(W.rows[-1][11:14], W.S.f.pose()[:3,3], rtol=0., atol=1e-12)
            W.S.ready_mast = False
            P.run(.3)
            self.assertEqual(len(P.scan), 0)
            self.assertIsNone(W.S.f.cloud)
            P.run(.4)
            self.assertGreater(len(P.scan), 0)
            P.w.faults['lidar_sector'] = (0., 2*np.pi)
            P.run(.5)
            self.assertEqual(len(P.scan), 0)
            self.assertIsNone(W.S.f.cloud)
            P.w.faults['mirror'] = {'share':.1}
            with self.assertRaisesRegex(ValueError, 'reflected'):
                P.run(.6)


if __name__ == '__main__':
    unittest.main()
