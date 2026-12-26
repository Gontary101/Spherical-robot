"""A barrier is wider than its centre. Test corner, footprint and clock."""
import numpy as np
import pytest

from campus_barrier import deployment, gap


def rollout(x, y, early=False, late=False):
    t = np.arange(60)/60
    names = ["lane0", "barrier"]
    p = np.zeros((len(t), 2, 5))
    p[:, 0, :2] = x, y
    p[:, 1, 2] = -20.
    p[int(not early)*7:(60 if late else 55), 1, :3] = 14.9, 25.6, 0.
    return names, t, p, p[:, 0, :2]


def test_actor_on_far_end_and_overhead():
    b = np.array([14.9, 25.6, 0.])
    assert abs(gap(np.array([14.904, 27., 0.]), b)+.286) < 1.e-8
    assert abs(gap(np.array([14.904, 27., 1.10]), b)-.1) < 1.e-8
    report = deployment(*rollout(14.904, 27.))
    assert report["review"] == ["lane0"]
    assert report["pedestrians"]["lane0"]["overlapped_ticks"] == report["deployed_ticks"]
    assert deployment(*rollout(14.904, 27.4))["review"] == []
    assert deployment(*rollout(15.191, 25.6))["review"]


def test_full_deployment_required():
    args = rollout(14., 25., early=True)
    with pytest.raises(ValueError):
        deployment(*args)
    assert deployment(*args, window=True)["window"]
    args = rollout(14., 25., late=True)
    with pytest.raises(ValueError):
        deployment(*args)
    args = rollout(14., 25.)
    args[2][31:37, 1, 2] = -20.
    with pytest.raises(ValueError):
        deployment(*args)
