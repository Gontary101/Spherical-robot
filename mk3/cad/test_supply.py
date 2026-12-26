"""Low-charge design checks and independent replay regressions."""
import contextlib
import importlib.util
import io
import unittest

import numpy as np

import audit_power as audit
import supply
import wiring


class Source(unittest.TestCase):
    def test_power_and_sag(self):
        average, peak, single = supply.stairs(audit.spec.RS04)
        self.assertAlmostEqual(average, 715.09750567)
        self.assertAlmostEqual(peak, 2580.05668934)
        self.assertAlmostEqual(single, 1629.30839002)
        for n, demand in ((2, peak), (1, single)):
            for voc in (41.6, 46.8, 54.6):
                d = supply.discharge(demand, n, voc)
                self.assertAlmostEqual(d.current_a * d.voltage_v, demand)
                self.assertAlmostEqual(d.voltage_v, voc - d.current_a * supply.PACK_OHM / n)
                self.assertGreater(d.voltage_v, voc / 2)
        self.assertAlmostEqual(supply.discharge(single, 1).current_a, 45.71307874)
        self.assertAlmostEqual(supply.discharge(average, 1).current_a, 18.23118217)

    def test_unrestricted_peak_fails_at_empty(self):
        peak = supply.stairs(audit.spec.RS04)[1]
        d = supply.discharge(peak)
        self.assertAlmostEqual(d.current_a, 69.61151158)
        self.assertAlmostEqual(d.voltage_v, 37.06364983)
        self.assertLess(80 / d.current_a, 1.2)
        self.assertAlmostEqual(d.reserve_w, -96.35298564)
        self.assertGreater(supply.discharge(peak, voc=supply.NOMINAL_V).reserve_w, 0)

    def test_exact_limits(self):
        for n, amps in ((1, 50.), (2, 80 / 1.2)):
            ceiling = supply.discharge(0, n).ceiling_w
            self.assertAlmostEqual(supply.discharge(ceiling, n).current_a, amps)
            self.assertLess(supply.discharge(ceiling + .001, n).reserve_w, 0)
        # High internal resistance moves the binding constraint to bus voltage.
        limit = supply.discharge(0, pack_ohm=.4).ceiling_w
        self.assertAlmostEqual(supply.discharge(limit, pack_ohm=.4).voltage_v, 34.5)
        self.assertEqual(supply.discharge(0, voc=33.).ceiling_w, 0.)
        self.assertEqual(supply.discharge(0).current_a, 0.)

    def test_impossible_or_invalid(self):
        for inputs in ((-1,), (1e5,), (1., 0), (1., 3), (float("nan"),),
                       (1., 2, 0.), (1., 2, 46., 0.), (1., 2, float("inf"))):
            with self.assertRaises(ValueError):
                supply.discharge(*inputs)

    def test_safety_factors(self):
        self.assertIn(("BMS", 60., 1.5, 2), supply.ratings(2))
        self.assertIn(("BMS", 60., 1.2, 1), supply.ratings(1))
        self.assertEqual((supply.BUS_MIN_V, supply.BUS_FACTOR), (30., 1.15))
        self.assertEqual((supply.WAGO_A, supply.AVERAGE_FACTOR), (41., 1.5))
        self.assertEqual([r[8] for r in wiring.W if "RS04" in r[1]], [20] * 4)


class Replay(unittest.TestCase):
    def test_peak_per_motor_and_no_regen_credit(self):
        u = np.array([[10., 10., 10., 0.]])
        w = np.array([[1., -2., -4., 0.]])
        v = np.array([[0., 2., -2., 0.]])
        d = audit.screen(u, w, v, False)
        self.assertAlmostEqual(d["requested_W"], 76 + 1/9 + .24*300/2.1**2 + 30)
        self.assertFalse(d["violation"])

    def test_branch_violation_with_positive_aggregate_margin(self):
        u = np.array([[120., 0., 0., 0.]])
        w = np.array([[1., 0., 0., 0.]])
        d = audit.screen(u, w, w, False)
        self.assertGreater(d["reserve_W"], 0.)
        self.assertTrue(d["violation"])
        self.assertEqual(d["steps_over_branch"], 1)

    def test_torque_limit(self):
        u = np.array([[81., 0., 0., 0.]])
        w = np.zeros_like(u)
        self.assertFalse(audit.screen(u, w, w, False)["violation"])
        self.assertEqual(audit.screen(u, w, w, False, 1)["steps_over_torque"], 1)
        w[0, 0] = 28.
        self.assertEqual(audit.screen(u, w, w, False)["steps_over_torque"], 1)

    def test_incomplete_or_corrupt(self):
        zeros = np.zeros((2, 4))
        x = audit.trace({"motors": np.zeros((2, 14))})
        self.assertTrue(audit.screen(*x)["final_post_speed_missing"])
        with self.assertRaises(ValueError):
            audit.trace(dict(applied=zeros, velocity=np.zeros((2, 10)), post_speed=zeros, checks=np.ones((2, 4))))
        with self.assertRaises(ValueError):
            audit.screen(zeros, zeros, zeros + float("nan"), False)
        with self.assertRaises(ValueError):
            audit.screen(zeros[:0], zeros[:0], zeros[:0], False)


@unittest.skipUnless(importlib.util.find_spec("cadquery"), "requires CAD environment")
class Integration(unittest.TestCase):
    def test_unrestricted_demand_is_rejected(self):
        import calc_body as body
        start = len(body.ROWS)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                avg = body.power()
                body.interconnect(avg)
            bad = [row[:2] for row in body.ROWS[start:] if row[6] < row[7]]
            self.assertEqual(bad, [("peak, 2 pack(s)", "contactor SW60B"),
                                   ("peak, 2 pack(s)", "motor feed (wiring.py)")])
        finally:
            del body.ROWS[start:]


if __name__ == "__main__":
    unittest.main()
