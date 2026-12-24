"""Geometry and authority of the optional synthetic heading request."""

import math
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

import mission_floor as bench
from follow_heading import moving_heading, set_heading


@pytest.mark.parametrize("a", [0., math.pi / 4, -math.pi / 2])
def test_reverse_infeasible_in_any_orientation(a):
    u = np.array([np.cos(a), np.sin(a)])
    assert moving_heading(2 * u, .8 * u, math.pi + a, .5) == pytest.approx(a)
    assert moving_heading(2 * u, .8 * u, a, .5) is None
    assert moving_heading(2 * u, .4 * u, math.pi + a, .5) is None
    assert moving_heading(2 * u, -.8 * u, math.pi + a, .5) is None


@pytest.mark.parametrize("v", [[.3, .8], [.5, .8], [np.nan, 0.]])
def test_radial_component_must_exceed_cap(v):
    assert moving_heading(np.array([2., 0.]), np.array(v), math.pi, .5) is None


def test_one_second_bearing_and_turn_hysteresis():
    x, v = np.array([2., 0.]), np.array([.8, .4])
    h = moving_heading(x, v, math.pi, .5)
    assert h == pytest.approx(math.atan2(.4, 2.8))
    assert moving_heading(x, v, math.pi / 3, .5, h) == h
    assert moving_heading(x, v, math.pi / 8, .5, h) is None
    assert moving_heading(x, -v, math.pi / 3, .5, h) is None


def setup_track():
    goal = dict(xy=np.array([1., 0.]), frame="odom", h=None)
    nav = SimpleNamespace(goal=goal, prior=None, sure=True, start=None, deaf=[], pos=np.zeros(3), yaw=math.pi, arrived=True)
    q = dict(x=np.array([3., 0.]), v=np.array([.8, 0.]), was=list(range(6)), t=2.)
    return nav, q


@pytest.mark.parametrize("change", ["passage", "stale", "lost", "startup", "unconfirmed", "deaf", "new"])
def test_withdraw_heading_without_new_motion_authority(change):
    nav, q = setup_track()
    set_heading(nav, q, None, 2., .5)
    assert nav.goal["h"] == 0. and not nav.arrived
    if change == "startup":
        nav.start = {}
    if change == "unconfirmed":
        nav.sure = "provisional"
    if change == "deaf":
        nav.deaf = ["lidar"]
    if change == "new":
        q["was"] = q["was"][:4]
    set_heading(nav, None if change == "lost" else q, change == "passage", 2.1 if change == "stale" else 2., .5)
    assert nav.goal["h"] is None
    np.testing.assert_array_equal(nav.goal["xy"], [1., 0.])
    assert q["t"] == 2.


def test_respects_stop_and_map_heading():
    nav, q = setup_track()
    nav.goal.update(frame="map", h=1.)
    set_heading(nav, q, None, 2., .5)
    assert nav.goal["h"] == 1. and nav.arrived
    nav.goal = None
    set_heading(nav, q, None, 2., .5)
    assert nav.goal is None


def test_optional_controller_keeps_command_and_waypoint():
    nav, q = setup_track()
    cls = bench.Trial("unknown", "forward", 5).controller
    m = cls(nav)
    m.t, m.task, m.person = 2., dict(observations_only=True), q
    m.passing = SimpleNamespace(active=None)
    cmd = object()
    with patch.object(bench.RevalidatedMission, "_follow", return_value=cmd):
        assert m._follow({}, cmd) is cmd
    assert nav.goal["h"] == 0.
    np.testing.assert_array_equal(nav.goal["xy"], [1., 0.])


def test_heading_windows_report_inclusive_observation_times():
    trial = bench.Trial("unknown", "forward", 5)
    nav, _ = setup_track()
    mission = SimpleNamespace(nav=nav, person=None)
    sim = SimpleNamespace(w=SimpleNamespace(peds=SimpleNamespace(dyn=[{"p": np.array([3., 0.])}])),
                          s={"v": 0.}, plane_xy=lambda: np.zeros(2), hits=[], falls=0)
    trial.sim = sim
    for i, h in enumerate((None, 0., 0., None, 1., None)):
        nav.goal["h"] = h
        sim.t = i / 10.
        trial.observe(sim, mission, lambda _: 2.)
    result = trial.report("follow", False, False)
    assert result["heading_windows_s"] == [[.1, .2], [.4, .4]]
    assert result["passed"] is False
