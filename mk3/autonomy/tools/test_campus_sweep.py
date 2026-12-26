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


def test_trajectory_bands_constrain_submillimetre_pass():
    import numpy as np
    import pytest
    from campus_sweep import trajectory_bands, box_bound
    theta = np.linspace(.92, .99, 150)
    speed = np.linspace(.911, 1.15, len(theta))
    v = speed[:, None] * np.stack((np.cos(theta), np.sin(theta)), axis=1)
    xy = np.cumsum(.02*v, axis=0)
    rows = np.round(np.column_stack((xy, np.zeros(len(xy)), theta, speed)), 3)
    lo, hi = trajectory_bands(rows)
    assert np.all(lo <= xy) and np.all(hi >= xy)
    assert (hi-lo).mean() < .0005
    rows[10, 0] += .002
    with pytest.raises(ValueError):
        trajectory_bands(rows)
    centre, extent = np.zeros(2), np.ones(2)
    p = np.array([[1.25, 1.], [1.25, 1.02]])
    assert .0098 < box_bound(p-.0001, p+.0001, centre, extent, .24) < .01
    # A corner pass with both ends clear and the swept interior crossing.
    p = np.array([[1.15, 1.1875], [1.1875, 1.15]])
    assert np.all(np.linalg.norm(p-1., axis=1) > .24)
    assert box_bound(p, p, centre, extent, .24) < 0.


def test_relative_motion_catches_crossing_between_clear_samples():
    import numpy as np
    from campus_sweep import pedestrian_pairs
    a = np.array([[-.1, 0.], [.1, 0.]])
    b = np.array([[.1, .47], [-.1, .47]])
    assert np.all(np.linalg.norm(a-b, axis=1) > .48)
    near = pedestrian_pairs([("a", a, .24), ("b", b, .24)], [0., .02])
    assert abs(near["gap_m"] + .01) < 1.e-12 and near["t_s"] == .01
    assert near["lower_m"] < near["gap_m"]
