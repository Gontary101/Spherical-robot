"""Numerical gates on two actual detections and a forecast, independent of track identity."""
from types import SimpleNamespace
import numpy as np
from cluster_gates import observed_pair_gate


def evaluate(centres,other=(.88,-.15),age=.4,permutation=False):
    tracks = [SimpleNamespace(person=True,seen=1.9),SimpleNamespace(person=True,seen=2.-age)]
    Z = np.array(centres, float)
    xy = np.array([[0.,0.],other])
    gate = np.array([.48,.95])
    if permutation:
        tracks.reverse()
        xy = xy[::-1]
        Z = Z[::-1]
        gate = gate[::-1]
    cost = np.linalg.norm(xy[:,None,:]-Z[None,:,:],axis=2)
    raw = cost < gate[:,None]
    allowed = observed_pair_gate(cost, gate, tracks, Z, 2., .1)
    assert not (allowed & ~raw).any()
    return np.argwhere(raw != allowed).tolist()


def test_single_body():
    Z=[[.01,.16],[.09,-.18]]
    assert evaluate(Z)==[[1,0],[1,1]]
    assert evaluate(Z,permutation=True)==[[0,0],[0,1]]


def test_independent_clusters():
    assert not evaluate([[.01,.26],[.09,-.24]])
    assert not evaluate([[.01,.16],[.09,-.18]], other=(.3,-.25))
    assert not evaluate([[.01,.16],[.09,-.18]],age=.1)


def test_single_detection():
    assert not evaluate([[.01,.16]])


def test_many_detections():
    assert not evaluate([[.01,.16],[.09,-.18],[.14,.24]])


def test_merged_return_gate():
    from cluster_gates import merged_return_gate
    def allowed(cost, age=.1, known=True):
        tracks = [SimpleNamespace(person=True, seen=1.9, r=.25),
                  SimpleNamespace(person=known, seen=2.-age, r=.25)]
        cost = np.asarray(cost)
        initial = cost < .50
        out = merged_return_gate(initial, cost, tracks, 2., .1)
        np.testing.assert_array_equal(initial, cost < .50)
        assert not (out & ~initial).any()
        return out.tolist()
    # The crossing produced two consecutive single centroids. Once two
    # returns reappear, no prediction is promoted to an observation.
    assert allowed([[.330], [.332]]) == [[False], [False]]
    assert allowed([[.367], [.328]], age=.2) == [[False], [False]]
    assert allowed([[.35], [.17]]) == [[True], [True]]
    assert allowed([[.33], [.32]], age=.3) == [[True], [True]]
    assert allowed([[.33], [.32]], known=False) == [[True], [True]]
    assert allowed([[.33, .11], [.32, .62]]) == [[True, True], [True, False]]


def test_shared_pair_requires_two_unmodified_measurement_stamps():
    from cluster_gates import merged_return_gate
    pair = [SimpleNamespace(id=n, seen=1.9, person=True, r=.25) for n in (71, 72)]

    def check(t, centres, keep=1.2):
        cost = np.asarray(centres)
        return merged_return_gate(cost < .6, cost, pair, t, .1, keep).tolist()

    middle = [[.33], [.32]]
    assert check(2., middle) == [[False], [False]]
    assert check(2.4, [[.15], [.42]]) == [[False], [False]]
    assert check(2.4, middle, 0.) == [[True], [True]]
    assert check(2.4, [[.15, .55], [.53, .16]]) == [[True, True], [True, True]]
    assert check(2.4, [[.15], [.46]]) == [[True], [True]]
    assert check(3.2, middle) == [[True], [True]]
    assert [k.seen for k in pair] == [1.9, 1.9]
    pair[0].seen = 2.3
    assert check(2.4, middle) == [[True], [True]]
