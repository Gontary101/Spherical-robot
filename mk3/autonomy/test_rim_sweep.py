import math
from types import SimpleNamespace
import numpy as np
from stack import Autonomy
from rim_sweep import Sweep
from perception import CELL


def sensor_map():
    n = 96

    def grid(dtype=float):
        return np.zeros((n, n), dtype=dtype)

    m = SimpleNamespace(h=grid(), t_hit=grid() - 1, hb=grid(np.int64), ev=grid())
    m.window = lambda xy, half: (slice(0, n), slice(0, n), np.array(xy) - half * CELL)
    return m


def test_vacant():
    m = sensor_map()
    s = Sweep.from_observations(m, np.zeros(2))
    assert s.count(np.array([[0.0, 0.0, 0.0], [0.0, 0.0, math.pi]])) == 2
    assert s.count(np.array([[0.0, 0.0, 3.13], [0.0, 0.0, -3.13]])) == 2
    assert s.stop(np.zeros(5), np.array([[0.0, 0.4]]))


def test_side_wall():
    m = sensor_map()
    # North face at y + 0.4 m. The path sweeps the leading arm.
    m.h[56:] = 0.35
    m.t_hit[56:] = 0.0
    m.hb[56:] = 4
    m.ev[56:] = 4.0
    for origin in ((0.0, 0.0), (15.0, -4.0)):
        s = Sweep.from_observations(m, origin)

        def count(paths):
            return s.count(np.array(paths) + [*origin, 0.0])

        assert count([[0.0, 0.0, 0.0], [0.0, 0.0, -math.pi]]) == 1
        assert count([[0.0, 0.0, 1.0], [0.0, 0.0, 0.5]]) == 2
        assert count([[0.0, 0.0, 1.0], [0.0, 0.0, 1.2]]) == 1
        assert count([[0.0, 0.0, 1.0], [0.0, -0.1, 1.0]]) == 2
        assert not s.stop(np.array([*origin, 1.0, 0.0, 0.0]), np.array([[0.0, 0.4]]))
        assert s.stop(np.array([*origin, 1.0, 0.0, 0.0]), np.array([[0.0, -0.4]]))


def test_no_ghost_obstacles():
    m = sensor_map()
    m.h[56:] = 0.35
    m.t_hit[56:] = 0.0
    m.hb[56:] = 4
    m.ev[56:] = 4.0
    nav = Autonomy()
    nav.map = m
    nav.prior = object()
    nav.p2m = None
    xy = np.zeros(2)
    assert nav._sweep(xy) is None
    nav.inspect_recovery_sweep = True
    assert not nav._sweep(xy).stop(np.array([0.0, 0.0, 1.0, 0.0, 0.0]), np.array([[0.0, 0.4]]))
    for name, value in [("ev", 0), ("t_hit", -1), ("hb", 1 << 16), ("h", np.nan)]:
        array = getattr(m, name)
        old = array.copy()
        array[56:] = value
        assert nav._sweep(xy).stop(np.array([0.0, 0.0, 1.0, 0.0, 0.0]), np.array([[0.0, 0.4]]))
        array[:] = old


def test_gate_veto_only():
    m = sensor_map()
    m.h[56:] = .35
    m.t_hit[56:] = 0.
    m.hb[56:] = 4
    m.ev[56:] = 4.
    n = Autonomy()
    n.map = m
    n.prior = object()
    n.p2m = None
    n._x0 = lambda: np.array([0.,0.,1.,0.,0.])
    n._crowd = lambda: np.empty((0,5))
    n._air = lambda **kwargs: 8.
    n.at_rim = 16
    field = np.full((96,96), .5, np.float32)
    n.view = SimpleNamespace(n=96, c=[-2.4,-2.4], D=field, beside_rims=lambda unused: (None,field))
    for way in (None, (1.,.8,0.,True)):
        n.way_out = way
        n.inspect_recovery_sweep = False
        assert n._gate(0., .4) == (0., .4)
        n.inspect_recovery_sweep = True
        assert n._gate(0., .4) == (0., 0.)
        assert n.stopped_by == 'wall'
        assert n._gate(0., -.4) == (0., -.4)


def test_explicit_trial():
    from play import Play

    trial = SimpleNamespace(nav=Autonomy(), stage=SimpleNamespace(log=[]), sim=SimpleNamespace(t=100.))
    assert trial.nav.inspect_recovery_sweep is False
    Play.enable_recovery_sweep(trial)
    Play.enable_recovery_sweep(trial)
    assert trial.nav.inspect_recovery_sweep is True
    assert len(trial.stage.log) == 1
    assert trial.stage.log[0]["t"] == 100.
    assert Autonomy().inspect_recovery_sweep is False
