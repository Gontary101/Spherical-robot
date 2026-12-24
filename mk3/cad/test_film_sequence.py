"""Both a collision and an escape must be resolved below the bulk mesh tolerance."""
from types import SimpleNamespace
import unittest

import light_flex as H
import sequence as S


class FilmMotion(unittest.TestCase):
    def test_both_hands(self):
        for side, sign in (("R", 1.), ("L", -1.)):
            with self.subTest(side=side):
                q, _ = H.local(side)
                lead, cap, guide = names = [s+"_"+side for s in ("led_lead", "flex_guide_cap", "flex_guide")]
                parts = [SimpleNamespace(name=n, shape=H.place(side, q[n[:-2]]), spec={}) for n in names]
                w = S.World(parts, [], [(cap, guide, "bonded")])
                outward, inward = (0, sign, 0), (0, -sign, 0)
                for d in (outward, inward):
                    self.assertFalse(w.free([lead], set(names), d)[0])
                self.assertFalse(w.free([cap], set(names), inward)[0])
                self.assertTrue(w.free([cap], set(names), outward)[0])
                self.assertTrue(w.free([lead], {lead, guide}, outward)[0])
                self.assertFalse(w.free([lead], {lead, guide}, inward)[0])


if __name__ == "__main__":
    unittest.main()
