"""Independent checks for the optional two-pack command allocator."""

import math
import unittest
from itertools import product

import numpy as np

import envelope as E
import torque_dispatch as D

RAW = (120.0, 120.0, 80.0, 80.0)
SLOW = (1.0, 1.0, 0.0, 0.0)
PERMISSION = dict(packs=2, voc=41.2, charge_ready=True)
PEAK = dict(PERMISSION, sustained=False)


class CommandTests(unittest.TestCase):
    def test_domain(self):
        for bad in (dict(packs=1), dict(packs=2.0), dict(packs=True), dict(sustained=None),
                    dict(charge_ready=1), dict(charge_ready=False), dict(voc=float("inf")),
                    dict(voc=float("nan")), dict(voc=41.19), dict(voc=53.3),
                    dict(voc=math.nextafter(D.MAX_VOC, math.inf))):
            with self.subTest(bad=bad), self.assertRaises(D.Infeasible):
                D.admit(RAW, SLOW, "rise", **(PEAK | bad))
        for bad in (None, {}, "1234", [0.0] * 5, [0.0] * 3, [0, 0, False, 0],
                    [0, 0, 0, np.nan], [0, np.inf, 0, 0], np.zeros((4, 1))):
            with self.subTest(bad=bad):
                with self.assertRaises(D.Infeasible):
                    D.admit(bad, SLOW, "stairs", **PEAK)
                with self.assertRaises(D.Infeasible):
                    D.admit(RAW, bad, "stairs", **PEAK)
        for t, y, case in ((RAW, SLOW, "other"), ((121.0,) * 4, SLOW, "stairs"),
                           (RAW, (-17.50001,) * 4, "rise"), (RAW, (17.50001,) * 4, "stairs")):
            with self.assertRaises(D.Infeasible):
                D.admit(t, y, case, **PEAK)
        for speed, braking in (([-1] * 4, None), (SLOW, [2] * 4),
                               (SLOW, [-1] * 4), (SLOW, [0, 0, 0, np.nan])):
            with self.assertRaises(D.Infeasible):
                D.allocate(RAW, speed, packs=2, sustained=False, braking=braking)

    def test_measurement_horizon(self):
        self.assertEqual(D.anticipated(SLOW, "stairs"), (2.5, 2.5, 2.5, 4.5))
        self.assertEqual(D.anticipated((17.5, -17.5, -2, 1), "rise"), (17.5, 17.5, 4, 3))
        self.assertEqual(D.admit(D.ZERO, D.ZERO, "rise", **(PEAK | dict(voc=D.MAX_VOC))), D.ZERO)

    def test_original_corner_and_quadrants(self):
        for lim in (D.STEADY, D.PEAK):
            self.assertFalse(E.assess(RAW, SLOW, lim).admitted)
            q = D.allocate(RAW, SLOW, packs=2, sustained=lim.sustained)
            self.assertTrue(E.assess(q, SLOW, lim).admitted)
            for s in product([-1.0, 1.0], repeat=4):
                signed = D.allocate(np.multiply(RAW, s), SLOW, packs=2, sustained=lim.sustained)
                np.testing.assert_array_equal(signed, np.multiply(q, s))
            currents = D.currents(q, SLOW)
            if lim.sustained:
                self.assertAlmostEqual(max(currents[:4]), lim.phase_a, places=7)
            else:
                self.assertAlmostEqual(currents[4], lim.feed_a[0], places=7)
                self.assertAlmostEqual(currents[8], lim.total_a, places=7)

    def test_bus_projection_stationarity(self):
        # No cap, braking or voltage constraint is active. The residual must
        # be parallel to the gradient of total power at the fitted point.
        raw = np.array([80.0, 84.0, 80.0, 81.0])
        w = np.array([1.0, 1.8, 1.1, 1.2])
        t = np.array(D.allocate(raw, w, packs=2, sustained=False))
        self.assertTrue(np.all(t < raw))
        check = E.assess(t, w, D.PEAK)
        self.assertTrue(check.admitted)
        self.assertGreater(check.voc_gap, 0.0)
        self.assertLess(check.load.feed_w.max(), 20.0 * E.FLOOR - 1.0)
        self.assertAlmostEqual(sum(check.load.feed_w) + D.PEAK.aux_w,
                               E.FLOOR * D.PEAK.total_a, places=6)
        gradient = 2 * D.COPPER * check.load.torque + check.load.speed
        multipliers = (raw - t) / (D.GAIN * gradient)
        np.testing.assert_allclose(multipliers, multipliers.mean(), rtol=1e-12)

    def test_high_voltage_and_no_idle(self):
        w = [17.5, 0, 0, 0]
        t = D.allocate(RAW, w, packs=2, sustained=False, braking=D.ZERO)
        check = E.assess(t, w, D.PEAK)
        self.assertTrue(check.admitted)
        self.assertLess(check.voc_gap, 1e-7)
        self.assertFalse(E.assess(np.array(t) * 1.00001, w, D.PEAK).root_ok)
        with self.assertRaises(D.Infeasible):
            D.allocate(D.ZERO, [20, 0, 0, 0], packs=2, sustained=False)

    def test_regeneration(self):
        pos = D.admit([45] * 4, [7] * 4, "rise", **PEAK)
        neg = D.admit([-45] * 4, [7] * 4, "rise", **PEAK)
        self.assertLess(sum(abs(x) for x in neg), sum(pos))
        self.assertAlmostEqual(D.MAX_VOC, 50.238787878787875)
        self.assertAlmostEqual(sum((D.GAIN * abs(x) + D.BIAS) * z
                                   for x, z in zip(neg, (10.1, 10.1, 9.1, 9.1))),
                               D.RETURN_W, places=6)

    def test_random_against_independent_envelope(self):
        rng = np.random.default_rng(35686)
        for name, j in (("stairs", [2.5, 2.5, 2.5, 4.5]), ("rise", [3.0] * 4)):
            raw = rng.uniform(-120, 120, (1024, 4))
            enc = rng.uniform(-17.5, 17.5, raw.shape)
            w = np.array([D.anticipated(y, name) for y in enc])
            for lim in (D.PEAK, D.STEADY):
                t = np.array([D.admit(q, y, name, sustained=lim.sustained, **PERMISSION)
                              for q, y in zip(raw, enc)])
                self.assertTrue((t * raw >= 0).all() and (abs(t) <= abs(raw)).all())
                self.assertTrue(E.assess(t, w, lim).admitted.all())
                self.assertTrue(E.assess(t, w * rng.random(w.shape), lim).admitted.all())
                opposing = np.maximum(0, np.minimum(w, j - np.sign(t) * enc) + 0.1)
                recovery = abs(t) * opposing + (0.1 + 0.01 * abs(t)) * (w + 0.1)
                self.assertTrue((recovery.sum(1) <= 41.2 * 10 / 0.55).all())


class DutyTests(unittest.TestCase):
    def test_default_and_refusal_atomicity(self):
        gate = D.Gate()
        t = gate.step(RAW, iter(SLOW), "rise", **PERMISSION)
        self.assertEqual(t, D.admit(RAW, SLOW, "rise", sustained=True, **PERMISSION))
        self.assertEqual(max(gate.d), 0.0)
        gate = D.Gate(dict.fromkeys(D.CHANNELS, 200.0))
        gate.step(RAW, SLOW, "stairs", **PERMISSION)
        d = gate.d
        self.assertGreater(max(d), 0.0)
        with self.assertRaises(D.Infeasible):
            gate.step(RAW, SLOW, "stairs", **(PERMISSION | dict(charge_ready=False)))
        self.assertEqual(gate.d, d)

    def test_capacity_and_partial_budget(self):
        for value in (None, False, -1.0, float("nan"), float("inf")):
            with self.assertRaises(D.Infeasible):
                D.Gate(dict.fromkeys(D.CHANNELS, value))
        with self.assertRaises(D.Infeasible):
            D.Gate({"bus": 1.0})
        budgets = dict.fromkeys(D.CHANNELS, 0.0)
        budgets["bus"] = 1.0
        gate = D.Gate(budgets)
        for _ in range(10):
            t = gate.step(RAW, SLOW, "stairs", **PERMISSION)
            self.assertTrue(E.assess(t, D.anticipated(SLOW, "stairs"), D.STEADY).admitted)
            self.assertEqual(max(gate.d), 0.0)

    def test_debt_is_largest_excess_over_trailing_intervals(self):
        gate = D.Gate(dict.fromkeys(D.CHANNELS, 14.0))
        trajectory = [RAW] * 6 + [D.ZERO] * 2 + [RAW] * 4 + [D.ZERO] * 100
        out, debt = [], []
        w = D.anticipated(SLOW, "stairs")
        for raw in trajectory:
            q = gate.step(raw, SLOW, "stairs", **PERMISSION)
            out.append(q)
            debt.append(gate.d)
            self.assertTrue(np.all(np.array(gate.d) <= gate.cap))
        self.assertGreater(max(out[0]), max(out[5]))
        self.assertGreater(max(out[8]), max(out[5]))
        increments = np.array([D.currents(t, w) for t in out])**2 - np.square(D.RATED)
        integral = np.cumsum(np.vstack([np.zeros(len(D.RATED)), D.DT * increments]), axis=0)
        expected = (integral - np.minimum.accumulate(integral, axis=0))[1:]
        np.testing.assert_allclose(debt, expected, rtol=1e-10, atol=1e-10)
        self.assertEqual(max(gate.d), 0.0)


if __name__ == "__main__":
    unittest.main()
