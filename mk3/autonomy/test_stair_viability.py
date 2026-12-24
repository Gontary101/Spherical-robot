"""Analytic and synthetic checks independent of MuJoCo."""
import math
import unittest

import numpy as np

from stair_viability import G, assistance_range, audit, evaluate, reserve
from stair_viability_replay import COLUMNS, windows


def table(n):
    rows = np.zeros(n, dtype=[(name, float) for name in COLUMNS])
    rows["tick"] = np.arange(n) - 50
    rows["mass_kg"] = 36.
    rows["h_m"] = .24
    return rows


class TestViability(unittest.TestCase):
    def test_constant_height_limit(self):
        # x'' = g*x/h with no torque, constant internal momentum. For
        # x(0)=-b, v(0)=sqrt(g/h)*b, x(t) tends to zero from the left.
        b, h, k, m = .12, .25, 1.4, 36.
        critical = math.sqrt(G/h) * b
        self.assertAlmostEqual(reserve(m, b, h, critical, 0, k, h), k)
        need, high = assistance_range(m, b, h, critical-.2, 0, k, floor=h, k_min=k,
                                      deadline=.2, speed=0)
        self.assertAlmostEqual(need, m*h*.2)
        self.assertEqual(need, high)

    def test_fixed_height_with_deadline(self):
        h, m, b, T = .25, 36., .12, .22
        w = math.sqrt(G/h)
        v0 = w*b / math.tanh(w*T)
        vf = w*b / math.sinh(w*T)
        # Exact solution reaches zero in T with speed vf. The deadline
        # term must be tight and raising the target must cost impulse.
        options = dict(floor=h, deadline=T, k_min=0.)
        args = m, b, h, v0, 0., 0.
        self.assertAlmostEqual(assistance_range(*args, **options, speed=vf)[0], 0.)
        self.assertAlmostEqual(assistance_range(*args, **options, speed=vf+.1)[0],
                               .1*m*h*math.exp(-w*T))

    def test_box_bounds(self):
        # vz straddles the change of sign of dS/db.
        x = np.array([.12, .3, 1.5, -4.])
        widths = np.array([.02, .05, .3, .15])
        options = dict(floor=.24, deadline=.2, speed=.25, k_min=0.)
        low, high = assistance_range(36, x[0], .24, *x[1:], **options, db=widths[0],
                                     dvx=widths[1], dvz=widths[2], dK=widths[3])
        self.assertLess(low, high)
        for b, vx, vz, K in np.random.default_rng(42).uniform(x-widths, x+widths, (200, 4)):
            need, _ = assistance_range(36, b, .24, vx, vz, K, **options)
            self.assertLessEqual(low, need)
            self.assertGreaterEqual(high, need)

    def test_variable_height_force_balance_converges(self):
        # Constant vx and vz, with changing K, require vertical force mg
        # and a moment tau=mg*b+K'. Check the independent quadratures.
        terminal_errors = []
        for n in (100, 400):
            dt = .25/n
            p = table(n+1)
            t = np.arange(n+1)*dt
            p["x_m"] = -.1 + .4*t
            p["h_m"] += .1*t
            p["vx_m_s"], p["vz_m_s"], p["K_Nms"] = .4, .1, -2*t
            p["rear_Nm"] = -36*G*p["x_m"]
            p["front_Nm"] = -2
            result = audit(p, .24, dt)
            self.assertAlmostEqual(result["balance_Nms"], 0.)
            self.assertAlmostEqual(result["residual_Nms"], 0., places=12)
            exact_terminal = math.exp(-math.sqrt(G*.24**3)*.25/(.24*.265))*36*.265*.4
            terminal_errors.append(abs(result["terminal_Nms"] - exact_terminal))
        self.assertLess(terminal_errors[-1], terminal_errors[0] / 3)

    def test_window_extraction_and_crossing(self):
        r = np.zeros((90, 58))
        r[:, 23:25] = (1, 5)
        r[:50, 26] = 2
        r[80:, 35] = 1
        self.assertEqual(list(windows(r)), [(50, 80, 5, 1)])
        p = table(81)
        p["rear_N"][:55] = 120
        p["x_m"] = (np.arange(81)-65) * .001
        p["vx_m_s"] = .5
        p["retreat"] = 1
        rows = list(evaluate(p))
        self.assertEqual([x["offset_ms"] for x in rows], [-100, 0, 10])
        self.assertEqual(rows[-1]["duration_ms"], 20)
        self.assertEqual((rows[-1]["crossed"], rows[-1]["retreat"]), (1, 1))
        p["tick"][1] = -50
        with self.assertRaises(ValueError):
            list(evaluate(p))

    def test_reject_invalid_box(self):
        for db in (-1., float("nan"), .1):
            with self.assertRaises(ValueError):
                assistance_range(36, .1, .25, .6, .2, 0., floor=.25,
                                 k_min=0., deadline=.2, speed=.25, db=db)


if __name__ == "__main__":
    unittest.main()
