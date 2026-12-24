"""Small deterministic tests. The slow paired drives are in follow_safe_bench.py."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from follow_safe import CornerMission, GuardedMission, PassingSpace, corner_times
from mission import KEEP


def row(x, y, identifier=7, age=0.):
    return identifier, x, y, 0., 0., .04, .6, .25, age


def sweep(space, start, v, age=0.):
    for i in range(7):
        t = i / 10
        p = np.array(start) + np.array(v) * t
        decision = space.choose(t, np.zeros(2), [row(*p, age=age)])
    return decision


def test_project_to_nearest_side_and_hold_across_a_reversal():
    space = PassingSpace()
    first = sweep(space, [1., 3.], [0., -1.])
    assert first.person == 7
    np.testing.assert_allclose(first.crossing, [1., 0.])
    np.testing.assert_allclose(first.goal, [1. - KEEP - .2, 0.])
    # Even after nominal time of passage, the person is still in the way.
    assert space.choose(4., first.goal, [row(1., -.2)]) is first
    assert space.choose(4.1, first.goal, [row(1., .1)]) is first
    assert space.choose(6., first.goal, [row(1., 2.)]) is None


@pytest.mark.parametrize("start,v,age", [
    ([.2, 3.], [0., 1.], 0.),  # away
    ([2., 3.], [0., -1.], 0.),  # enough room
    ([0., 9.], [0., -1.], 0.),  # too far in the future
    ([.2, 3.], [0., -1.], .1),  # only predictions
    ([0., 1.], [0., 0.], 0.),  # still
])
def test_no_passage(start, v, age):
    assert sweep(PassingSpace(), start, v, age) is None


def test_corner_geometry():
    np.testing.assert_allclose(corner_times([.5, 0], [0, -1], [1, -3]), [2, 3])
    assert corner_times([.5, 0], [.5, .01], [1, 0]) is None
    assert corner_times([0, 0], [0, 1], [1, 0]) is None


def experiment(cls=CornerMission, opt=True):
    track = SimpleNamespace(id=7, z0=np.array([2., 2.]), t0=5., hits=10)
    nav = SimpleNamespace(prior=None, pos=np.zeros(3), tracker=SimpleNamespace(tracks=[track]),
                          track=Mock(), goal={}, stop=Mock())
    m = cls(nav)
    m.follow(observations_only=opt)
    m.task = m.tasks.pop()
    m._start()
    m.t = 6.
    m.person = dict(id=1, t=0., x=np.zeros(2), v=np.array([1., 0.]), others={8}, was=[])
    return m


def test_only_fresh_unique_candidate_and_all_bystanders_accounted_for():
    m = experiment()
    a, b = row(2., 3.), row(-5., -5., 8)
    assert m._again(m.person, [a, b]) == [a]
    assert not m._again(m.person, [a])
    assert not m._again(m.person, [a, b, row(2., -3., 9)])
    assert not m._again(m.person, [row(2., 3., age=.1), b])
    m.nav.tracker.tracks[0].t0 = 3.
    m.t = 4.
    assert not m._again(m.person, [a, b])


def test_experiment_disabled_without_age_gate():
    m = experiment(opt=False)
    assert not m._again(m.person, [row(2., 3.), row(-5., -5., 8)])


def test_passing_does_not_change_observation_clock_or_override_current_command():
    m = experiment(GuardedMission)
    m.nav.people = [row(1., .1, age=.5)]
    passage = sweep(m.passing, [1., 3.], [0., -1.])
    m.t = 2.
    cmd = dict(v=0., w=0., hold=True)
    assert m._follow({}, cmd) is cmd
    assert m.person["t"] == 0.
    assert m.state == "searching"
    np.testing.assert_allclose(m.nav.track.call_args[0][0], passage.goal)


def test_timeout_and_stationary_loss_keep_the_stop_request():
    m = experiment(GuardedMission)
    m.nav.people = [row(1., .1, age=.5)]
    sweep(m.passing, [1., 3.], [0., -1.])
    m.nav.stop.side_effect = lambda: setattr(m.nav, "goal", None)
    m.person["v"][:] = 0.
    m._empty = lambda q: False
    m.t = 2.
    m._follow({}, {})
    m.nav.stop.assert_called_once()
    m.nav.track.assert_not_called()
    m.t = m.GIVE_UP + .1
    m._follow({}, {})
    assert m.task is None and m.results[-1]["result"] == "failed"
    m.nav.track.assert_not_called()


def test_stale_returns_do_not_extend_the_committed_waypoint():
    space = PassingSpace()
    first = sweep(space, [1., 3.], [0., -1.])
    assert space.choose(1., first.goal, [row(1., 2., age=.4)]) is first
    assert space.choose(4., first.goal, [row(1., .2, age=3.4)]) is None
