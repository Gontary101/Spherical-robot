"""Known-answer cases for the cold load patterns and moment transfer."""
import math
import unittest
from unittest.mock import patch

import numpy as np

import calc_room as B
import paired_frame as P


class Transfer(unittest.TestCase):
    def test_equal_opposite_wrenches(self):
        # Sum wheel and frame loads about the hub. A known ground wrench
        # must remain unchanged after all internal station forces cancel.
        rng = np.random.default_rng(42)
        for t in (0., math.pi/2, math.pi, 4.93):
            stations = [(a, b, t+d, .08) for a,b,d in
                        ((252.,262.,0.),(262.,274.,.10),(280.,287.,-.31))]
            inward = np.array([0.,-1.,0.])
            for _ in range(10):
                N = rng.uniform(0.,100.,len(stations))
                G = rng.normal(size=5)*np.array([12000.,14000.,9000.,5e5,9e5])
                q = G.copy()
                contact = np.zeros(3)
                for (a,b,phi,_), force in zip(stations,N):
                    e = np.array([math.cos(phi), 0., math.sin(phi)])
                    q[:3] -= force*inward
                    q[3:] -= force*np.cross(B.R_EDGE*e, inward)[[0,2]]
                    contact += force*np.cross(.5*(a+b)*e, inward)
                row = dict(q=q, N=N, F=N.sum())
                W = P.combinations(stations, row, True)
                wrench = np.array([W[f"hub L{i}"] for i in range(6)])
                expected = np.array([*G[:3], G[3], 0., G[4]])
                np.testing.assert_allclose(np.r_[wrench[:3]+N.sum()*inward,
                                                  1e3*wrench[3:]+contact],
                                           expected, rtol=2e-13, atol=1e-8)
                original = P.combinations(stations, row, False)
                self.assertAlmostEqual(original['hub L3'], q[3]/1e3)
                self.assertAlmostEqual(original['hub L5'], q[4]/1e3)

    def test_bad_field(self):
        for N in ([-.01], [np.nan], [1.,2.], [1.01]):
            with self.assertRaises(ValueError):
                P.combinations([(252.,262.,0.,.04)], dict(q=np.ones(5), N=N, F=1.), True)

    def test_replay_each_distinct_extremum(self):
        calls = []

        class Ring:
            def stretched(self, n):
                calls.append(n.tolist())
                return .98, 1.1, (247, 110)

        cases = [dict(N=np.array(n)) for n in ((0.,42.),(2.,2.),(60.,1.))]
        for i, count in ((0,2), (2,1)):
            calls.clear()
            with patch.object(B, 'peak_strain', return_value=(1.9, (245,10), i)):
                linear, _, results = B.cold_extrema(Ring(), cases)
            self.assertEqual(len(calls), count)
            self.assertEqual(calls[0], [60.,1.])
            self.assertEqual(set(results), {2,i})
            self.assertAlmostEqual(linear, 1.9)
            self.assertAlmostEqual(results[2]["reaction"], .98*61)


if __name__ == "__main__":
    unittest.main()
