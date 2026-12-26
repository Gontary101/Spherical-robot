"""Deployment on occupied floor, queued crossing and unchanged route."""
from types import SimpleNamespace
import pickle

import cloudpickle
import numpy as np
import pytest

from barrier_clearance import BarrierGuard
from lane_clearance import steer
from play import Stage


class Route:
    def segment(self, p, q):
        return True

    def clear(self, p):
        return True


def setup():
    stage = Stage({}, [], True)
    stage.actors.lane_plan = Route()
    stage.actors.lane_event = dict(holds=0, steers=0)
    guard = BarrierGuard(stage)
    return stage, guard, stage.actors.find("lane0")


def test_occupied_footprint_and_restart():
    stage, guard, walker = setup()
    sim = SimpleNamespace(plane_xy=lambda: np.array([21., 25.7]))
    walker["p"][:] = [14.9, 26.99]
    assert not stage.way_blocked(None, sim, None, 1.)
    assert not guard.box["here"] and guard.event["delays"] == 1
    assert stage.blocked is None
    again = pickle.loads(pickle.dumps(stage))
    assert again.actors.barrier_guard is again.way_blocked
    walker = again.actors.find("lane0")
    walker["p"][:] = [14.50, 26.99]
    assert again.way_blocked(None, sim, None, 1.1)
    assert again.actors.find("barrier")["here"]
    # Play.keep also stores the active event's nested removal callback.
    deployed = cloudpickle.loads(cloudpickle.dumps(again))
    assert deployed.way_blocked.stage is deployed
    deployed.blocked(sim, None, 41.1)
    assert deployed.actors.find("barrier")["here"]
    deployed.blocked(sim, None, 41.2)
    assert not deployed.actors.find("barrier")["here"]
    assert again.actors.find("barrier")["here"]
    with pytest.raises(ValueError):
        BarrierGuard(again)


def test_wait_for_removal_at_both_ends():
    stage, guard, walker = setup()
    sim = SimpleNamespace(plane_xy=lambda: np.array([21., 25.7]))
    assert stage.way_blocked(None, sim, None, 2.)
    for sign, y in ((-1, 24.15), (1, 27.05)):
        walker["p"][:] = 14.9+sign*.6, y
        direction = np.array([-sign, 0.])
        assert guard.intersects(walker["p"], direction)
        assert not guard.intersects(walker["p"], -direction)
        np.testing.assert_equal(steer(stage.actors, walker, direction, direction, sim.plane_xy()), [0., 0.])
    assert guard.event["holds"] == 2
    sim.plane_xy = lambda: np.array([22.6, 25.7])
    stage.blocked(sim, None, 4.)
    assert not guard.box["here"]
    np.testing.assert_equal(steer(stage.actors, walker, direction, direction, sim.plane_xy()), direction)
    assert not guard.intersects(walker["p"], direction)
