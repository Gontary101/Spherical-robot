"""The plate study varies the blank independently of the wheel and printed trim."""
import unittest
import calc_ring

import body as B
import probe_trim as P


class PlateScreen(unittest.TestCase):
    def test_combinations(self):
        matrix = P.cases(True)
        self.assertEqual(len(matrix), 52)
        self.assertEqual(set(matrix), {(a, y, s) for a in range(0, 181, 15) for y in (142, 155) for s in (False, True)})
        self.assertEqual(P.cases(False), [(45, 155, False)])

    def test_envelopes(self):
        self.assertEqual(P.profile("stock"), {"blank_radius": 246.})
        self.assertEqual(P.profile("relief")["trim"].start, 27.)
        self.assertEqual(P.profile("broad")["trim"].start, 18.)
        with self.assertRaises(ValueError):
            B.side_plate(**P.profile("broad"), **P.profile("uniform"))
        with self.assertRaises(ValueError):
            P.profile("unknown")

    def test_uniform_reproduces_isolated_blank(self):
        reference = B.side_plate()
        actual = B.side_plate(**P.profile("uniform"))
        self.assertTrue(actual.isValid())
        self.assertEqual(len(actual.Solids()), 1)
        self.assertLess(abs(actual.Volume() - reference.Volume()), .001)
        self.assertEqual(B.R_SLOT, 246.)
        self.assertEqual(B.R_PLATE, 244.5)
        self.assertEqual(calc_ring.R_PLATE, B.R_PLATE)
