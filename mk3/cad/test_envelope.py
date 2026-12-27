"""Numerical cross-checks and refusal witnesses. No archives required."""

import math
import unittest

import audit_power as published
import branch_power
import numpy as np
import spec
import supply

import audit_envelope as audit
import envelope as e

Z = np.zeros(4)
BASE = e.limits()


class Model(unittest.TestCase):
    def test_constants_and_order(self):
        self.assertEqual(e.AXES, ("wheelL", "wheelR", "armF", "armR"))
        self.assertEqual(e.FLOOR, 34.5)
        self.assertEqual(e.M["T_peak"], 120.0)
        self.assertEqual(e.M["I_peak"], 90.0)
        self.assertEqual([x[4] for x in e.FEEDS], [0.35, 0.35, 0.45, 0.45])
        self.assertAlmostEqual(e.AUX + 4 * supply.DRIVER_IDLE_W, 76 + 1 / 9)
        self.assertAlmostEqual(BASE.total_a, 80 / 1.2)
        self.assertAlmostEqual(e.limits(1).total_a, 40)
        self.assertAlmostEqual(e.limits(2, sustained=True).total_a, 41 / 1.5)
        self.assertAlmostEqual(e.limits(1, sustained=True).total_a, 20)
        self.assertAlmostEqual(
            e.limits(2, e.Box(unequal_share=0.25)).total_a, 40 / 0.75
        )
        np.testing.assert_array_equal(e.limits(sustained=True).feed_a, [12, 12, 8, 8])
        np.testing.assert_allclose(
            e.limits(box=e.HOT).feed_r,
            np.array([0.70, 0.70, 0.90, 0.90]) * 0.0083 * 1.2358,
        )

    def test_original_design_reproduced(self):
        report = audit.design()
        dual, single = report["2"], report["1"]
        self.assertTrue(dual["published_failed"])
        self.assertAlmostEqual(dual["current_a"], 69.61151158)
        self.assertAlmostEqual(dual["reserve_W"], -96.35298564)
        self.assertAlmostEqual(dual["branch_A"], 24.46, 2)
        self.assertFalse(dual["nominal"]["peak"]["admitted"])
        self.assertFalse(single["published_failed"])
        self.assertAlmostEqual(single["current_a"], 45.71307874)
        self.assertFalse(single["nominal"]["peak"]["admitted"])

    def test_nominal_high_root(self):
        rng = np.random.default_rng(1337)
        t, w = rng.uniform(-65, 65, (700, 4)), rng.uniform(0, 7, (700, 4))
        for packs in (1, 2):
            lim = e.limits(packs)
            check = e.assess(t, w, lim)
            v, _, _, i = e.point(check.load, lim)
            p = (supply.copper(t, spec.RS04) + abs(t) * w).sum(
                axis=1
            ) + supply.auxiliary()[0]
            direct = [supply.discharge(row, packs) for row in p]
            np.testing.assert_allclose(
                v, [x.voltage_v for x in direct], atol=2.0e-12, rtol=0.0
            )
            np.testing.assert_allclose(
                i, [x.current_a for x in direct], atol=1.0e-11, rtol=0.0
            )
            np.testing.assert_array_equal(
                check.root_ok,
                np.array([x.current_a <= lim.total_a for x in direct])
                & (v >= e.FLOOR)
                & (check.load.feed_w <= 20 * v[:, None]).all(axis=1),
            )

    def test_spec_inverse_and_braking(self):
        rng = np.random.default_rng(430)
        t = rng.uniform(0.0, 120.0, (700, 4))
        w = rng.uniform(0.0, 22.0, t.shape)
        q = e.assess(t, w, BASE).load
        for voltage in (34.5, 39.8, 41.6, 48.0):
            expected = np.array(
                [
                    spec.torque_limit(speed * 30 / math.pi, voltage)
                    for speed in w.ravel()
                ]
            ).reshape(w.shape)
            np.testing.assert_array_equal(t <= expected, q.motor_v <= voltage)
        # Raw fixed-floor power and the traction-only speed check pass in braking.
        t = np.array([[-10.0, 0.0, 0.0, 0.0]])
        w = np.array([[19.9, 0.0, 0.0, 0.0]])
        self.assertFalse(published.screen(t, w, w, False)["violation"])
        self.assertEqual(branch_power.envelope(t, w, e.M)[0], 1.0)
        self.assertFalse(e.assess(t, w, BASE).root_ok[0])
        self.assertTrue(e.assess(Z, w[0], BASE).admitted)
        self.assertFalse(e.assess(-t, w, BASE).root_ok[0])

    def test_conductor_equations_and_monotonicity(self):
        # Independent Jacobi iteration uses all four terminal voltages directly.
        rng = np.random.default_rng(7)
        for packs in (1, 2):
            for sustained in (False, True):
                lim = e.limits(packs, e.STRESS, sustained)
                t = rng.uniform(-1, 1, (2000, 4)) * rng.uniform(0, 80, (2000, 1))
                w = rng.uniform(0, 17, t.shape)
                t *= (
                    np.minimum(
                        1.0,
                        np.sqrt(1300.0 / (e.assess(t, w, lim).load.feed_w.sum(axis=1))),
                    )[:, None]
                    ** 2
                )
                c = e.assess(t, w, lim)
                q = c.load
                k = 1
                while (q.feed_w.sum(axis=1) > 1600).any() and k <= 4:
                    t[q.feed_w.sum(axis=1) > 1600] *= 0.8
                    c = e.assess(t, w, lim)
                    q = c.load
                    k += 1
                bus = np.full(len(t), lim.voc)
                term = np.full_like(t, lim.voc)
                for _ in range(55):
                    ia = q.feed_w / term
                    total = lim.aux_w / bus + ia.sum(axis=1)
                    bus = lim.voc - lim.source_r * total
                    term = bus[:, None] - ia * lim.feed_r
                np.testing.assert_allclose(ia * term, q.feed_w, atol=1.0e-10, rtol=0.0)
                ok = (
                    (q.torque <= lim.torque_nm)
                    & (q.phase <= lim.phase_a)
                    & (ia <= lim.feed_a)
                    & (term >= np.maximum(e.FLOOR, q.motor_v))
                ).all(axis=1) & (total <= lim.total_a)
                np.testing.assert_array_equal(ok, c.root_ok)
                self.assertTrue(ok.any() and (~ok).any())
                lo = e.assess(t * rng.random(t.shape), w * rng.random(w.shape), lim)
                self.assertFalse((c.admitted & ~lo.admitted).any())
                easier = e.assess(t, w, e.limits(packs, e.HOT, sustained))
                self.assertFalse((c.admitted & ~easier.admitted).any())

    def test_uncertainty_fails_closed(self):
        for kwargs in (
            {"kt_loss_frac": 1.0},
            {"bus_w": -3.0},
            {"r_frac": float("nan")},
            {"speed_rad_s": float("inf")},
            {"unequal_share": 0.51},
        ):
            with self.assertRaises(ValueError):
                e.Box(**kwargs)
        for box in (e.Box(shared_ohm=0.9), e.Box(branch_contact_ohm=2.0)):
            with self.assertRaises(ValueError):
                e.limits(2, box)
        for n in (0, 3, True):
            with self.assertRaises(ValueError):
                e.limits(n)
        for w in ([1.0, 2.0, 3.0], Z - 1.0, [Z], Z + math.nan, Z + math.inf):
            with self.assertRaises(ValueError):
                e.assess(Z, w, BASE)
        self.assertFalse(e.assess(Z, Z, e.limits(box=e.Box(bus_w=200.0))).admitted)
        self.assertFalse(e.assess(Z, Z, e.limits(box=e.Box(voc_drop_v=8.0))).admitted)


class Refusals(unittest.TestCase):
    def test_source_only(self):
        t = np.full(4, 106.0)
        c = e.assess(t, Z, BASE)
        _, term, ia, current = e.point(c.load, BASE)
        self.assertTrue((term > e.FLOOR).all() and (ia < 20.0).all())
        self.assertGreater(current, BASE.total_a)
        self.assertFalse(c.root_ok)
        self.assertTrue(c.flags["fixed_total"])
        self.assertFalse(c.flags["fixed_branch"])

    def test_branch_only(self):
        c = e.assess([120, 0, 0, 0], [1, 0, 0, 0], BASE)
        _, _, ia, current = e.point(c.load, BASE)
        self.assertGreater(ia[0], 20)
        self.assertLess(current, BASE.total_a)
        self.assertFalse(c.root_ok)
        self.assertFalse(c.flags["fixed_total"])
        self.assertTrue(c.flags["fixed_branch"])

    def test_solved_but_conservative_guard(self):
        c = e.assess([108, 0, 0, 0], [1, 0, 0, 0], BASE)
        self.assertTrue(c.root_ok)
        self.assertFalse(c.admitted)
        self.assertTrue(c.flags["fixed_branch"])

    def test_rated_is_separate(self):
        t = [50, 0, 0, 0]
        c = e.assess(t, Z, BASE)
        _, _, ia, _ = e.point(c.load, BASE)
        self.assertLess(ia[0], 4.0)
        self.assertGreater(c.load.phase[0], 27.0)
        self.assertTrue(c.admitted)
        self.assertTrue(e.assess(t, Z, e.limits(sustained=True)).flags["phase"])
        self.assertEqual(
            e.advice(t, Z, packs=2, box=e.NOMINAL)["simulator"],
            "PEAK_ONLY_DURATION_UNKNOWN",
        )
        self.assertEqual(
            e.advice(Z, Z, packs=2, box=e.STRESS)["simulator"], "SUSTAINED_BOX"
        )

    def test_margin_and_axis(self):
        t = np.array([[120.0, 120.0, 80.0, 80.0], [30.0, 0.0, 0.0, 0.0], [0.0] * 4])
        w = np.array(
            [[1.0, 1.0, 0.0, 0.0], [7.0, 7.0, 0.0, 0.0], [21.0, 0.0, 0.0, 0.0]]
        )
        t0, w0 = t.copy(), w.copy()
        margin = e.margin(t, w, BASE)
        self.assertAlmostEqual(120 * margin[0], 103.5424213)
        self.assertEqual(margin[1], 1.0)
        self.assertTrue(np.isnan(margin[2]))
        self.assertTrue(e.assess(t[0] * margin[0], w[0], BASE).admitted)
        self.assertFalse(e.assess(t[0] * (margin[0] + 1.0e-8), w[0], BASE).admitted)
        self.assertTrue(np.isnan(e.margin(t[0], w[0], BASE, axis=0)))
        adv = e.advice(t[2], w[2], packs=2, box=e.NOMINAL)
        self.assertIsNone(adv["peak"]["common_scale"])
        bounds = e.advice(Z, Z, packs=2, box=e.NOMINAL)["peak"]["conditional_Nm"]
        for j, b in enumerate(bounds):
            self.assertTrue(e.assess(np.eye(4)[j] * b, Z, BASE).admitted)
        self.assertFalse(e.assess(bounds, Z, BASE).admitted)
        np.testing.assert_array_equal(t, t0)
        np.testing.assert_array_equal(w, w0)

    def test_horizon(self):
        w = e.horizon([-4, 1, 1, 1], Z + 0.2, Z + 100, latency_s=0.006, hold_s=0.002)
        np.testing.assert_allclose(w, [5, 2, 2, 2])
        with self.assertRaises(ValueError):
            e.horizon(Z, Z, Z, latency_s=-1.0, hold_s=0.002)
        reserve = e.speed_reserve([50, 0, 0, 0], w, BASE)
        self.assertTrue(e.assess([50, 0, 0, 0], w + reserve, BASE).admitted)
        self.assertFalse(e.assess([50, 0, 0, 0], w + reserve + 1.0e-6, BASE).admitted)
        self.assertIsNone(e.speed_reserve(Z, Z + 30, BASE))


class Recording(unittest.TestCase):
    def test_runs_and_windows(self):
        info = audit.runs(np.array([1, 1, 0, 0, 1, 1, 1], bool))
        self.assertEqual(
            info, {"count": 5, "runs": 2, "longest_ms": 6.0, "first_index": 0}
        )
        i = np.r_[np.zeros(120), np.ones(50) * 4.0, np.zeros(330)][:, None]
        stats = audit.currents(i)
        self.assertEqual(stats["rms_100ms_A"], [4.0])
        self.assertAlmostEqual(stats["I2t_A2s"][0], 1.6)
        self.assertAlmostEqual(stats["rms_1000ms_A"][0], math.sqrt(1.6))

    def test_trace_clipped_or_incomplete(self):
        z = {
            "applied": np.zeros((2, 4)),
            "velocity": np.zeros((2, 10)),
            "post_speed": np.zeros((2, 4)),
            "command": np.ones((2, 4)),
            "checks": np.zeros((2, 4)),
        }
        with self.assertRaisesRegex(ValueError, "clipped"):
            audit.raw(z, 2)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            audit.raw({"motors": np.zeros((2, 14))}, 2)


if __name__ == "__main__":
    unittest.main()
