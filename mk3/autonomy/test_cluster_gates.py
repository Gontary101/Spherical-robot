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
