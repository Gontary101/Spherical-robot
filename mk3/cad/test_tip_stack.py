"""Cross-check shaft grip in four finished tip joints and the LC7 lap check."""
import math
import unittest

import arm as A
import calc_arm as calc


class TipStack(unittest.TestCase):
    def test_engagement_from_actual_solids(self):
        module = A.build()
        by_name = {p.name: p for p in module["parts"]}
        joints = [j for j in module["joints"] if j.name.startswith("tip_end_screw_")]
        expected = calc.tip_threads()
        self.assertEqual(len(joints), 4)
        self.assertEqual({j.name[-2:] for j in joints}, set(expected))
        parts = {n: by_name[n] for j in joints for n in j.members}
        self.assertEqual(len(A.kernel.apply_joints(parts, joints)), 4)
        for j in joints:
            k = j.name[-2:]
            with self.subTest(k=k):
                self.assertEqual(j.info["tapped_in"], "tip_shaft_" + k[0])
                self.assertEqual((j.d, j.head, j.L), (8, "FHCS", 25))
                self.assertEqual(j.grade, "10.9" if k[0] == "F" else "8.8")
                self.assertAlmostEqual(j.info["engagement"], expected[k], places=7)
                self.assertAlmostEqual(j.info["grip"], j.L - expected[k], places=7)
                self.assertAlmostEqual(j.info["tapped_depth"] - expected[k], 3.5, places=7)

    def test_rows_use_engagement_and_keep_the_rear_reserve(self):
        previous = calc.ROWS[:]
        try:
            calc.ROWS.clear()
            calc.tip()
            tight = {p: (desc, v, sf) for c, p, desc, v, _, _, sf, _ in calc.ROWS
                     if c == "tightening"}
        finally:
            calc.ROWS[:] = previous
        for part, length, grade in (("M8 in the tip shaft", 10.95, "10.9"),
                                    ("M8 in the rear tip shaft", 10.5, "8.8")):
            description, tau, sf = tight[part]
            self.assertIn(f"{length:g} mm", description)
            self.assertAlmostEqual(tau * (0.75 * math.pi * 8 * length), calc.preload(8, grade))
            self.assertAlmostEqual(tau * sf, 0.577 * calc.SY["c45"])
            self.assertGreater(sf, 1.5)
        self.assertLess(10.5, calc.tip_threads()["R0"])

    def test_shaft_recession_does_not_change_the_other_three_threads(self):
        initial, short = calc.tip_threads(), calc.tip_threads(A.INNER_BOSS_L - 0.40)
        self.assertAlmostEqual(initial["F1"], 10.95)
        self.assertAlmostEqual(short["F1"], 10.60)
        for k in ("F0", "R0", "R1"):
            self.assertEqual(initial[k], short[k])

    def test_effective_overlap_against_combined_lc7(self):
        torque = calc.W1 * calc.MU_TYRE * calc.RT * 0.001
        minimum = calc.inner_bond_min(torque, calc.W1L)
        self.assertAlmostEqual(minimum, 11.91182, places=5)
        # Work back from the active area. Use the same combined load in both cases.
        area = math.pi * 15 * minimum
        self.assertAlmostEqual((calc.BOND / 1.5 * area)**2,
                               (torque / 0.0075)**2 + calc.W1L**2)
        self.assertLess(12 - 0.4, minimum)
        self.assertLess(minimum, A.INNER_BOND_MIN)
        self.assertLessEqual(A.INNER_BOND_MIN, A.BOND_L)
        self.assertAlmostEqual(A.INNER_BOSS_L, 12.0)
        self.assertAlmostEqual(A.INNER_BOSS_L - A.INNER_BOND_MIN, 0.08)
        self.assertGreater(calc.inner_bond_min(torque + 0.1, calc.W1L), A.BOND_L)
        self.assertEqual(minimum, calc.inner_bond_min(-torque, -calc.W1L))

    def test_outside_domain(self):
        for bad in [float("inf"), float("nan"), 0., -1., 12.01]:
            with self.assertRaises(ValueError):
                calc.tip_threads(bad)
        for bad in [(0.0, math.nan), (math.inf, 3.0), (0.0, 0.0, 0.0), (0.0, 1.0, 1.5, -1.0)]:
            with self.assertRaises(ValueError):
                calc.inner_bond_min(*bad)


if __name__ == "__main__":
    unittest.main()
