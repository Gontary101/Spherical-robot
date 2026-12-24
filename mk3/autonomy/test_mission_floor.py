"""Small checks for the optional, synthetic mission bench."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

import test_mission as cases
import mission_floor as bench
from lowlevel import FLAT, LowLevel
import ride
from follow_safe import Passage


@pytest.mark.parametrize("changes", [
    {"model": object()}, {"name": "other"}, {"Rs": np.diag([1., -1., -1.])},
    {"hmap": np.zeros((2, 2))}, {"steps": [(0., 0., 1., 1., .01)]},
    {"statics": [dict(wall=False, kind="box")]},
])
def test_certificate_rejects_nonfixture(changes):
    w = cases.world()
    bench.check_fixture(w)
    vars(w).update(changes)
    with pytest.raises(ValueError):
        bench.check_fixture(w)


def test_no_low_boxes():
    w = cases.world()
    w.statics[0]["verts"][:, 2] *= 0.1
    with pytest.raises(ValueError):
        bench.check_fixture(w)


def test_low_level_and_local_caps_expire_together_on_loss():
    ll = SimpleNamespace(V_OWN=.5, V_KNOWN=2.)
    nav = SimpleNamespace(sure=True, start=None, deaf=[], local=SimpleNamespace())
    bench.apply_floor_profile(ll, nav)
    assert ll.smooth and nav.local.v_max == 2.
    for state in ({"sure": False}, {"sure": "provisional"}, {"deaf": ["bad"]}, {"start": {}}):
        with patch.dict(vars(nav), state):
            bench.apply_floor_profile(ll, nav)
            assert not ll.smooth and nav.local.v_max == .5


def test_projection_commits_side_but_preserves_parallel_progress():
    passage = Passage(7, 3., np.array([3., 1.]), np.array([1., 1.]))
    np.testing.assert_allclose(bench.project(np.array([-4., 7.]), passage), [3., 7.])
    np.testing.assert_allclose(bench.project(np.array([4., 7.]), passage), [4., 7.])


def test_real_low_level_permission_is_bounded():
    ll = LowLevel()
    state = dict(pos=np.zeros(3), pitch=0., yaw=0., qF=0., qR=0., v=0.)
    ll.smooth = True
    assert ll.allowed(state, 1., .02, FLAT) > ll.V_OWN
    assert ll.foot.gate == ll.ride.gate == ride.GATE_KNOWN
    assert ll.allowed(state, -1., .02, FLAT) >= -ll.V_BACK
    for _ in range(14):
        v = ll.allowed(state, 1., .02, FLAT)
    assert not ll.smooth and v <= ll.V_OWN
    assert ll.foot.gate == ll.ride.gate == ride.GATE


def test_unknown_does_not_authorize_smooth():
    trial = bench.Trial("unknown", "history", 5)
    sim = SimpleNamespace(t=0., s={"v": 0.}, ll=LowLevel(), w=cases.world())
    trial.observe(sim, SimpleNamespace(nav=None), cases.air)
    assert not sim.ll.smooth and trial.controller is bench.Mission


def test_reject_modified_wall():
    w = cases.world()
    w.statics[0]["verts"][0, 0] += .01
    with pytest.raises(ValueError):
        bench.check_fixture(w)


def prepared_trial(q_t, passage_id):
    """Mission._follow has already emitted a nominal target and a command."""
    nav = SimpleNamespace(state="drive", arrived=False, trail=[1], pos=np.array([0., 0., 0.]),
                          goal={"xy": np.array([3., 1.])}, people=[])
    nav.track = lambda x: nav.goal.update(xy=x.copy())
    passage = None if passage_id is None else Passage(
        passage_id, 3., np.array([0., 2.]), np.array([0., 0.]))
    return SimpleNamespace(
        nav=nav, t=1., task={"observations_only": True}, data={},
        _waiting_place=lambda passage, q: passage.goal, passing=SimpleNamespace(choose=lambda *args: passage, active=passage),
        person={"x": np.array([4., 0.]), "id": 8, "t": q_t})


@pytest.mark.parametrize("seen, yielding, expected", [
    (1., None, [4. - bench.KEEP, 1.]),   # guide may stop at the hit
    (1., 7, [4. - bench.KEEP, 2.]),      # keep moving along the passing line
    (1., 8, [0., 2.]),                  # let the oncoming guide pass
    (0., 7, [0., 2.]),                  # no progress on predictions
    (0., None, [3., 1.]),               # leave the original search target alone
])
def test_follow_target_and_command(seen, yielding, expected):
    m = prepared_trial(seen, yielding)
    cmd = object()
    with patch.object(bench.Mission, "_follow", return_value=cmd):
        assert bench.ProjectedMission._follow(m, {}, cmd) is cmd
    np.testing.assert_allclose(m.nav.goal["xy"], expected)
    assert m.person["t"] == seen


def test_respects_stop():
    m = prepared_trial(1., 7)
    m.nav.goal = None
    with patch.object(bench.Mission, "_follow", return_value=None):
        bench.ProjectedMission._follow(m, {}, None)
    assert m.nav.goal is None


def test_waiting_update_requires_support_and_cannot_accumulate():
    g = Passage(7, 3., np.array([3., 1.]), np.array([1., 1.]))
    hits = [(0., np.array([1., 1.])), (.1, np.array([1., 1.])), (.2, np.array([2., 1.]))]
    bench.update_waiting_place(g, hits)
    np.testing.assert_allclose(g.goal, [3., 1.])
    hits.append((.3, np.array([1.3, 1.])))
    expected = [1.3 + bench.KEEP + .20, 1.]
    for _ in range(10):
        bench.update_waiting_place(g, hits)
        np.testing.assert_allclose(g.goal, expected)
    bench.update_waiting_place(g, hits[:3])
    np.testing.assert_allclose(g.goal, expected)
    np.testing.assert_allclose(g.crossing, [1., 1.])


def test_waiting_update_requires_a_fresh_guide_hit():
    hits = [(t, np.array([0., .6])) for t in (0., .1, .2)]
    for seen, who, expected in ((0., 8, 2.), (1., 7, 2.), (1., 8, .6 + bench.KEEP + .20)):
        m = prepared_trial(seen, who)
        m.passing.history = {who: hits}
        g = bench.RevalidatedMission._waiting_place(m, m.passing.active, m.person)
        np.testing.assert_allclose(g, [0., expected])


@pytest.mark.parametrize("state, passage, remaining", [
    ("arrived", 8, []), ("drive", 8, [1]), ("arrived", None, [1])])
def test_intentional_wait_restarts_progress_window(state, passage, remaining):
    m = prepared_trial(1., passage)
    m.nav.state = state
    with patch.object(bench.Mission, "_follow", return_value=None):
        bench.ProjectedMission._follow(m, {}, None)
    assert m.nav.trail == remaining


@pytest.mark.parametrize("finished, beyond, accepted", [
    (True, [], True), (True, ["front"], False), (False, [], False)])
def test_load_flags_also_veto_machine_readable_verdict(finished, beyond, accepted):
    trial = bench.Trial("unknown", "history", 0, loads=True)
    trial.loads = SimpleNamespace(result=lambda: dict(beyond=beyond))
    trial.sim = SimpleNamespace(hits=[], falls=0)
    trial.speeds = [(0., .1)]
    report = trial.report("provisional", True, finished)
    assert report["mission_passed"] is finished
    assert report["passed"] is accepted
