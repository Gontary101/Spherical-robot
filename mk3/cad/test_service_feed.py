"""No bond release by omission, no discontinuous exit through the printed land."""
import unittest
from unittest.mock import Mock
from types import SimpleNamespace

import sequence as S
import service as SV
from base import box


class ServiceFeed(unittest.TestCase):
    def test_two_segments_keep_the_same_obstacles(self):
        for side, sign in ((SV.LEFT_RIM, -1), (SV.RIGHT_RIM, 1)):
            with self.subTest(side=side):
                steps = SV.JOBS[side]
                w = Mock()
                w.free.return_value = (True, None)
                name, _, _, path, undo = next(x for x in steps if isinstance(x[3], SV.Withdrawal))
                self.assertIn("bond", undo)
                first = (0, sign, 0)
                offset = (0, sign*12., 0)
                group, left = ["pins", "guide"], {"pins", "guide", "print", "plate"}
                self.assertTrue(SV.path_free(w, group, left, path)[0])
                self.assertEqual(w.free.call_args_list, [
                    unittest.mock.call(group, left, first, far=12.),
                    unittest.mock.call(group, left, (1, 0, 0), off=offset)])
                row = SV.motion(name, path, 2)
                self.assertEqual(row["first"]["direction"], list(first))
                self.assertEqual(row["first"]["mm"], 12.)
                self.assertIn(side, SV.LATCH)
                self.assertEqual(5, sum(p[2].startswith("UNIT:rim piece") for p in steps))

    def test_both_legs_are_required(self):
        path = SV.Withdrawal((0, -1, 0), 12., (1, 0, 0))
        for leg in range(2):
            w = Mock()
            w.free.side_effect = [(True, None)]*leg + [(False, "panel")]
            ok, msg = SV.path_free(w, ["pins"], {"pins", "panel"}, path)
            self.assertFalse(ok)
            self.assertIn("panel", msg)
            self.assertEqual(w.free.call_count, leg + 1)
        for travel in (0., -3., float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                SV.Withdrawal((0, -1, 0), travel, (1, 0, 0))
        with self.assertRaises(ValueError):
            SV.Withdrawal((0, 2, 0), 12., (1, 0, 0))

    def test_moving_laminate_against_bulk_part(self):
        for name in ("flex_guide_L", "flex_cover_L", "flex_return0_R", "led_lead_R"):
            # 60-micron coating against a rectangular rigid surface. Only
            # one direction separates the bonded pair after the cut.
            plate = "plate_L"
            parts = [SimpleNamespace(name=name, shape=box(0, 1, -.06, 0, 0, 1), spec={}),
                     SimpleNamespace(name=plate, shape=box(-1, 2, 0, 3, -1, 2), spec={})]
            w = S.World(parts, [], [(name, plate, "bonded")])
            self.assertAlmostEqual(w.fit(name, plate), S.FILM_OFFSET)
            self.assertTrue(w.free([name], set(w.P), (0, -1, 0))[0])
            self.assertFalse(w.free([name], set(w.P), (0, 1, 0))[0])


if __name__ == "__main__":
    unittest.main()
