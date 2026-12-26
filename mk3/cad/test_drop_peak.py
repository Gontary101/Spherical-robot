"""Stress influence functions compared to full direct superposition."""
import os
import unittest

import numpy as np
import calc_drop as D


def fixture(size=27, modes=13):
    rng = np.random.default_rng(9541)
    tet = rng.normal(size=(size,4,3))*.16+np.array([[0,0,0],[1.3,0,0],[0,1.3,0],[0,0,1.3]])
    pairs = [(0,1),(1,2),(2,0),(0,3),(2,3),(1,3)]
    mids = np.stack([(tet[:,i]+tet[:,j])*.5 for i,j in pairs],axis=1)
    frame = D.Frame.__new__(D.Frame)
    frame.X = np.concatenate((tet,mids+.01*rng.normal(size=mids.shape)),axis=1).reshape(-1,3)
    frame.U = rng.normal(size=(len(frame.X),3,modes))*1.e-5
    T = np.arange(len(frame.X)).reshape(-1,10)
    return frame,T


class TestPeak(unittest.TestCase):
    def compare(self, frame, T, loads):
        full = frame.stress(T,loads)
        gpu = os.environ.get("GYRA_DROP_CUDA") == "1"
        v, col = frame.stress_peak(T,loads,block=11,combinations=17,cuda=gpu)
        np.testing.assert_allclose(v,full.max(1),rtol=3e-12,atol=5.e-12)
        np.testing.assert_array_equal(col,full.argmax(1))

    def test_curved_tetrahedra_all_gauss_points(self):
        frame,T = fixture()
        w = np.random.default_rng(547).normal(size=(13,49))
        w[2::3] = 0.
        self.compare(frame,T,w)
        self.compare(frame,T,w[:,:1])

    def test_zero_and_ties(self):
        f,t = fixture()
        w = np.zeros((13,38))
        self.compare(f,t,w)
        w[10,12] = w[10,29] = 1.
        w[10,7] = -1.
        self.compare(f,t,w)

    def test_hydrostatic_motion(self):
        f,t = fixture()
        f.U[:,:,0] = f.X*1.e-3
        v, _ = f.stress_peak(t,np.eye(13,1))
        np.testing.assert_allclose(v,0.,atol=1.e-11)

    def test_invalid_loads(self):
        f,t = fixture()
        for w in [np.empty((13,0)),np.full((13,1),np.inf),np.zeros((12,2))]:
            with self.assertRaises(ValueError):
                f.stress_peak(t,w)
