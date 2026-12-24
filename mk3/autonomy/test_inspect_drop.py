"""Experimental observation detour. The fixture contains no privileged map."""

from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from inspect_drop import CELL, RANGE, select
from play import Play
from stack import Autonomy


def scenario():
    # 10 m of previously inspected smooth floor. A contradiction concerns
    # a few cells near the middle of the direct path.
    n = 200

    def grid(dtype=float):
        return np.zeros((n, n), dtype=dtype)

    m = SimpleNamespace(N=n, org=np.array([-5., -5.]), h=grid(), t_seen=grid() + 3.,
                        t_hole=grid() - 1., t_hit=grid() - 1., gone=grid(), votes=grid())
    m.idx = lambda x, y: (int((y + 5.) / CELL), int((x + 5.) / CELL))
    T = SimpleNamespace(m=m)
    for k in ("tall", "known", "low", "steep", "stood", "rim", "drop", "edge", "look"):
        setattr(T, k, grid(bool))
    T.known[:] = True
    T.stood[99:102, :] = True
    T.drop[100, 99:102] = True
    T.rim[97:104, 96:105] = True
    T.low[:] = T.drop
    T.tall[:] = T.rim
    m.t_hole[T.drop] = 2.
    return SimpleNamespace(T=T, here=np.array([3., 0.]), goal=np.array([-3., 0.]))


def test_one_inspection():
    f = scenario()
    T = f.T
    original = [x.copy() for x in (T.drop, T.rim, T.tall, T.low, f.goal)]
    assert select(f, f.here, 12., .5, 10.) is None
    aim = select(f, f.here, 80., .5, 11.)
    assert .8 < aim[0] < 1.4
    assert select(f, f.here, 5., .5, 12.) is not None
    assert select(f, aim, 5., .5, 13.) is None
    assert select(f, aim, 80., .5, 14.) is None
    for a, b in zip(original, (T.drop, T.rim, T.tall, T.low, f.goal)):
        np.testing.assert_array_equal(a, b)


@pytest.mark.parametrize("attr, value", [
    ("h", -.2), ("h", np.nan), ("t_seen", 2.), ("t_hit", 3.), ("gone", 1.), ("votes", 1.),
])
def test_no_plateau(attr, value):
    f = scenario()
    getattr(f.T.m, attr)[f.T.drop] = value
    assert select(f, f.here, 80., .5, 10.) is None


def test_no_history():
    f = scenario()
    f.T.stood[:] = False
    assert select(f, f.here, 80., .5, 10.) is None


@pytest.mark.parametrize("attr", ["low", "tall", "edge", "steep", "drop", "rim"])
def test_no_safe_spot(attr):
    f = scenario()
    getattr(f.T, attr)[:, 112:180] = True
    assert select(f, f.here, 80., .5, 10.) is None


@pytest.mark.parametrize("change", ["new_risk", "coverage", "no_drop", "map_shift", "torn_map"])
def test_abort_when_observation_no_longer_valid(change):
    f = scenario()
    assert select(f, f.here, 80., .5, 10.) is not None
    if change == "new_risk":
        f.T.low[:, 112:180] = True
    if change == "coverage":
        f.T.known[:] = False
    if change == "no_drop":
        f.T.drop[:] = False
    if change == "map_shift":
        f.goal[0] += 1.5
    if change == "torn_map":
        f.T.m.org += 5.
    assert select(f, f.here, 80., .5, 11.) is None
    assert f.inspection["done"]


@pytest.mark.parametrize("column, reachable", [(80, True), (64, True), (40, False)])
def test_next_viewpoint_requires_overlap(column, reachable):
    f = scenario()
    old = select(f, f.here, 80., .5, 10.)
    T = f.T
    # A mocked scan resolves one warning and reports a different one.
    T.tall[:] = T.rim[:] = T.drop[:] = T.low[:] = False
    T.drop[100, column] = True
    T.rim[97:104, column-3:column+4] = True
    T.low[:] = T.drop
    T.tall[:] = T.rim
    centre = f.inspection["centre"].copy()
    aim = select(f, old, 2., .5, 22.)
    if reachable:
        assert aim[0] < old[0] - .9
        assert np.linalg.norm(aim - centre) <= RANGE
    else:
        assert aim is None
    assert T.drop[100, column]


def test_progress_extends_stall_window_only():
    f = scenario()
    select(f, f.here, 80., .5, 10.)
    soft, hard = f.inspection["stall"], f.inspection["end"]
    f.here[0] -= .2
    assert select(f, f.here, 80., .5, soft - 2.) is not None
    assert f.inspection["stall"] == soft
    f.here[0] -= .3
    assert select(f, f.here, 80., .5, soft - 1.) is not None
    assert f.inspection["stall"] > soft
    assert f.inspection["end"] == hard
    assert select(f, f.here, 80., .5, hard) is None


def test_explicit_run_option(monkeypatch):
    monkeypatch.setenv("GYRA_INSPECT_DROPS", "1")
    nav = Autonomy()
    assert not nav.inspect_drops
    run = SimpleNamespace(nav=nav, stage=SimpleNamespace(log=[]), sim=SimpleNamespace(t=2.))
    Play.enable_drop_inspection(run)
    Play.enable_drop_inspection(run)
    assert nav.inspect_drops
    assert run.stage.log == [{"event": "drop inspection enabled", "t": 2.}]


def test_unreachable_observation_falls_back_to_real_goal():
    f = scenario()
    nav = Autonomy()
    nav.go_to(f.goal, frame="map")
    nav.p2m = (1., 0., 0., 0.)
    nav.tracker = SimpleNamespace(tracks=[])
    nav.pos[:2] = f.here
    nav.inspect_drops, nav.low = True, False
    nav.far_was, nav.t_far, nav.t_near = 80., 8., 10.
    calls = []

    def far(*args, observation=None):
        calls.append(observation)
        f.observation = observation

    nav.field = f
    f.goal_h = None
    f.atlas = object()
    f.V = object()
    f.far = far
    f.far_at = lambda xy: 80. if f.observation is None else np.inf
    f.near = f.keep = lambda *args: None
    with patch.object(nav, "_shut_in"):
        nav._plan_field(10.)
    assert len(calls) == 2 and calls[0] is not None and calls[1] is None
    assert f.inspection["done"]
    assert not nav.arrived and nav.far_was == 80.
    np.testing.assert_array_equal(nav.goal["xy"], [-3., 0.])
