"""Integration of station numbering, the contact sweep and refined load replay."""
import io
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import calc_room as C
from probe_rim import regrid
from probe_support import sweep


class SupportSweep(unittest.TestCase):
    def test_sweep(self):
        # The two outer sectors centred at -44 and 224 degrees miss the print.
        st = [s for s in C.STN if -42. < np.degrees(s[2]) < 222.]
        n = len(st)
        self.assertEqual(n, 87)
        wheels = [SimpleNamespace(lab=s, m=SimpleNamespace(U=np.zeros(1), pk=np.zeros(1)), load=lambda *a: {})
                  for s in ("nominal", "softest shell")]
        pl = SimpleNamespace(st=st, face=np.zeros(n), ring=SimpleNamespace(S=.5 * np.eye(n)))
        W = 2. * np.eye(n + 1)
        W[0, n] = W[n, 0] = -1.
        loose = SimpleNamespace(st=pl.st, face=pl.face, a=np.radians([-36.]), r=np.array([245.]),
                                metal=[[0]], W=W, gap=np.array([.2]))

        def stop(H, pl, y, mass, height, turn, o, support):
            free = np.ones(n)
            free[0] = -3.
            N = support.contact(free, np.ones(n, bool))
            return dict(N=N, support_N=support.last.force[n:])

        with patch.object(C, "rim", return_value=1.5 * np.eye(n)), patch.object(C, "stop", stop), redirect_stdout(io.StringIO()):
            data = sweep(pl, loose, wheels, True)
        N = regrid(pl.st, data["stations"], [r["N"] for r in data["cases"]])
        self.assertEqual(N.shape, (480, 87))
        np.testing.assert_allclose(N[:, 0], 1.16)
        np.testing.assert_allclose(N[:, 1:], 0.)
        self.assertAlmostEqual(data["diagnostic"]["possible_trim_overlap_max_N"], .48)
        loose.face = np.zeros(n) + .1
        with self.assertRaises(AssertionError):
            sweep(pl, loose, wheels, True)
