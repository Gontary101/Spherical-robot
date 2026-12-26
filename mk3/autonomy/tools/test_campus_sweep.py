"""Between-frame and telemetry precision regressions."""
from campus_sweep import bound_interval, ROUND_M


def test_constant_motion_with_rounding():
    lo, gap, _, n = bound_interval(lambda _: .003, .020, .003, .003)
    assert n > 0 and gap == .003 and 0. < lo < .003-ROUND_M
    assert bound_interval(lambda _: .0005, 0., .0005, .0005)[0] < 0.


def test_hidden_intersection_away_from_midpoint():
    def signed(u):
        return abs(.02*u-.006)-.001
    lo, gap, u, n = bound_interval(signed, .02, signed(0.), signed(1.))
    assert n > 1 and lo < 0. and gap <= 1.e-10 and .15 < u < .4
