"""Independent checks for loaded arm-tip reactions and clutch sharing."""
import math
import unittest

import numpy as np

import calc_arm as arm


class Envelope(unittest.TestCase):
    def test_from_contact_wrenches(self):
        # Direct 3D force and moment construction. Include both side signs and the axial endpoint.
        rng = np.random.default_rng(20261228)
        for wheels in [(arm.A.TW,), (arm.A.TW, arm.A.TW2), (-19.2, 72.3)]:
            for P, H in [(arm.W1, arm.W1L), (arm.W1B, 90.), (500., 0.), (0., 80.)]:
                yb, yt = rng.uniform(22., 29.), rng.uniform(59., 66.)
                alpha = np.linspace(math.acos(min(1., arm.T / arm.L / max(P, 1.))), math.pi/2, 2001)
                u = np.column_stack((-np.sin(alpha), np.zeros_like(alpha), np.cos(alpha)))
                peak = 0.
                for wheel in wheels:
                    for side in (-H, H):
                        force = P * u + (0., side, 0.)
                        radius = np.array([arm.L, wheel - yb, 0.]) - arm.RT * u
                        mx, my, mz = np.cross(radius, force).T
                        self.assertLessEqual(np.abs(my).max(), arm.T + 1e-8)
                        peak = max(peak, np.hypot(mx, mz).max() / (yt - yb))
                self.assertAlmostEqual(peak, arm.trunnion_peak(P, H, wheels, yb, yt), places=9)

    def test_reported_rows(self):
        original, beyond = arm.ROWS, arm.BEYOND
        try:
            arm.ROWS, arm.BEYOND = [], []
            arm.weight()
            factors = {(case, part, q.split(",")[0]): (sf, need) for case, part, q, _, _, _, sf, need in arm.ROWS}
        finally:
            arm.ROWS, arm.BEYOND = original, beyond
        sf, minimum = factors["LC7", "61902 trunnion", "static load"]
        self.assertAlmostEqual(sf, 1.4652978865563757)
        self.assertEqual(minimum, 1.5)
        sf1, single = factors["LC7", "one-way clutches", "one alone"]
        sf2, pair = factors["LC7", "one-way clutches", "both"]
        self.assertAlmostEqual(sf1, 1.212514403957875)
        self.assertAlmostEqual(sf2, 2 * sf1)
        self.assertEqual((single, pair), (1.3, 2.0))
        self.assertLess(sf1, single)
        self.assertGreater(sf2, pair)
        self.assertEqual({k for k, (v, limit) in factors.items() if v < limit}, set(arm.ACCEPTED))
        self.assertAlmostEqual(factors["LC7b", "61902 trunnion", "static load"][0], 1.7428031566077582)

    def test_limits_on_both_sides(self):
        x = arm.lc7_limits()
        C0 = arm.A.COTS["61902"]["C0"]
        self.assertAlmostEqual(x["trunnion_C0_min_N"], 2293.0491)
        self.assertAlmostEqual(x["side_at_full_load_N"], 77.18679015)
        self.assertAlmostEqual(x["load_at_full_side_N"], 363.12056738)
        for offset in (-1., 0., 1.):
            p1 = arm.trunnion_peak(x["load_N"], x["side_at_full_load_N"] + offset,
                                    (arm.A.TW, arm.A.TW2), 27., 62.)
            p2 = arm.trunnion_peak(x["load_at_full_side_N"] + offset, x["side_N"],
                                    (arm.A.TW, arm.A.TW2), 27., 62.)
            for reaction in (p1, p2):
                if offset:
                    self.assertLess((C0/reaction - 1.5)*offset, 0.)
                else:
                    self.assertAlmostEqual(C0/reaction, 1.5)

    def test_torque_sharing(self):
        x = arm.lc7_limits()
        self.assertAlmostEqual(x["clutch_demand_Nm"], .9 * 39.7 * 9.81 * .04)
        self.assertAlmostEqual(x["single_min_Nm"], 18.2265876)
        self.assertAlmostEqual(x["mu_at_unit_factor"], 1.09126296356)
        self.assertAlmostEqual(x["mu_at_target"], .83943304889)
        ratio = x["largest_share_at_pair_target"]
        self.assertAlmostEqual(ratio, .606257201979)
        for share in (.5, .60, ratio, .61, .8, 1.):
            actual = 17. / (max(share, 1-share) * x["clutch_demand_Nm"])
            self.assertEqual(actual >= 2. - 1e-12, share <= ratio)

    def test_domain(self):
        for p, h, wheels, yb, yt in [
            (-1., 3., [0.], 0., 1.), (1., -3., [0.], 0., 1.), (1., 3., [], 0., 1.),
            (1., 3., [0.], 1., 1.), (1., 3., [0., math.nan], 0., 1.),
            (math.nan, 3., [1.], 0., 1.), (1., 3., [1.], 0., math.inf),
        ]:
            with self.assertRaises(ValueError):
                arm.trunnion_peak(p, h, wheels, yb, yt)


if __name__ == "__main__":
    unittest.main()
