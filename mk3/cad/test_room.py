"""Known-answer checks for calc_room.py with synthetic loads. No CAD build or physical measurements."""
import io
import json
import math
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import calc_drop as D
import calc_room as R


def rigid_wheel():
    """Two edge nodes, zero shell deflection, enough for a rigid motion or a single rim station."""
    m = SimpleNamespace(X=np.array([[260., 69.], [270., 69.]]), U=np.zeros((1, 6)))
    pair = SimpleNamespace(P_cr=1., hub=lambda u: (0., 0., 0.))
    return SimpleNamespace(m=m, lab="test", ring=np.arange(2), pair=pair, stop=m.U, P=np.zeros((4, 6)))


def tetrahedron():
    xyz = np.array([[0., 0., 0.], [2., 0., 0.], [0., 3., 0.], [0., 0., 4.]])
    edges = ((0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3))
    return np.vstack([xyz, [(xyz[i] + xyz[j]) / 2 for i, j in edges]])


def synthetic_rim():
    """One PA12 element, three wheel stations, one unilateral flange support."""
    ring = R.calc_ring.Ring.__new__(R.calc_ring.Ring)
    ring.X, ring.T, ring.sound, ring.D = tetrahedron(), np.arange(10)[None, :], np.array([True]), D
    ring.sets, ring.metal, ring.gap = [0, 1, 2], [3], np.array([.1])
    ring.W = np.eye(4)
    ring.W[2, 3] = ring.W[3, 2] = -.5
    ring.st = R.STN[:3]
    ring.places = lambda st: ring

    def motion(sets, forces):
        a, b, _, reaction = forces.reshape(4, -1)
        u = np.zeros((10, 3, len(a)))
        u[:, 0] = .01 * ring.X[:, 0, None] * (a + b) + .002 * ring.X[:, 1, None] * reaction
        return u
    ring.motion = motion
    return ring


class Room(unittest.TestCase):
    def test_response_basis(self):
        ring = R.calc_ring.Ring.__new__(R.calc_ring.Ring)
        rng = np.random.default_rng(42)
        ring.X = np.zeros((70, 3))
        ring.sets = [np.arange(i, i + 2) for i in range(29)]
        ring.metal = [np.arange(30, 34)]
        ring.free = np.arange(4, 210)
        ring.dof = np.arange(210) - 4
        a = rng.normal(size=(206, 206))
        c = a @ a.T
        ring.solve = lambda b: c @ b
        stations = ring.sets + ring.metal
        f = rng.normal(size=(30, 5))
        f[::2] = 0.
        f[:, 2] *= 1e-15
        f[:, 4] = 0.
        expected = ring.responses(f)
        W = ring.flex(stations)
        self.assertIsNone(ring.basis)
        np.testing.assert_allclose(ring.flex(stations, retain=True), W)
        np.testing.assert_allclose(ring.responses(f), expected, atol=1e-12)
        np.testing.assert_allclose(ring.responses(f[:, 2])[:, :, 0], expected[:, :, 2], atol=1e-24)
        self.assertEqual(ring.flex(stations).shape, W.shape)
        self.assertIsNone(ring.basis)

    def test_normal_through_centre(self):
        for y in (107.5, 142., 190., 250.):
            H = rigid_wheel()
            c = R.Case(H, y, R.C.normal(y), 0., 1500., o={"U": H.m.U})
            # A normal on the sphere has no torque about its centre. At the two bearings,
            # r1 + r2 = Fr and y1*r1 + y2*r2 = 0.
            self.assertAlmostEqual(c.Fr * y - c.Fa * c.rc, 0., places=8)
            r2 = -c.Fr * R.yb[0] / R.LB
            np.testing.assert_allclose((c.a, c.sl), R.shaft(c.Fr - r2, r2), atol=1e-14)
        flat = R.Case(H, 90., (-1., 0.), 0., 1500., o={"U": H.m.U}, flat=True)
        self.assertEqual(flat.rc, R.C.R)
        r2 = flat.Fr * (90. - R.yb[0]) / R.LB
        np.testing.assert_allclose((flat.a, flat.sl), R.shaft(flat.Fr - r2, r2))

    def test_axial_translation_and_tilt(self):
        H = rigid_wheel()
        c = R.Case(H, 142., R.C.normal(142.), 0., 0., o={"U": H.m.U})
        strap = ([0., 1.], np.zeros((2, 2)))
        c.shape = [(strap, strap)] * 10
        c.seat = [(0.001, -0.75, 0.3)]
        # Load ray along x. Rigid shift (0.3, -0.75, 0) and rotation 0.001 about z at O.
        for th in (0., math.pi / 2, math.pi):
            got, = c.moved(th, H.ring, np.array([3, 3]), H.m.X)
            radial = np.array([math.cos(th), 0., math.sin(th)])
            points = np.outer(H.m.X[:, 0], radial)
            points[:, 1] = H.m.X[:, 1]
            u = [0.3, -0.75, 0.] + np.cross([0., 0., 0.001], points - R.O)
            np.testing.assert_allclose(got, np.c_[u @ radial, u[:, 1]] - R.PLAY, atol=1e-14)

    def test_unilateral_contact(self):
        # The second station opens under the first one's pressure. The third misses the rim.
        G = np.array([[2., 1., 0.], [1., 2., 0.], [0., 0., 1.]])
        free = np.array([-4., -1., -8.])
        meets = np.array([True, True, False])
        N = R.rim_forces(G, free, meets)
        np.testing.assert_allclose(N, [2., 0., 0.])
        np.testing.assert_allclose((free + G @ N)[meets], [0., 1.])
        # Two simultaneous contacts.
        np.testing.assert_allclose(R.rim_forces(G, np.array([-4., -5., 0.]), meets), [1., 2., 0.])

    def test_failed_contact_is_not_a_pass(self):
        with self.assertRaisesRegex(RuntimeError, "did not converge"):
            R.rim_forces(np.array([[-1.]]), np.array([-1.]), np.array([True]))
        with self.assertRaisesRegex(RuntimeError, "nonfinite"):
            R.rim_forces(np.eye(1), np.array([np.nan]), np.array([True]))

    def test_simultaneous_bend(self):
        from flange_contact import Mixed
        H = rigid_wheel()
        pl = SimpleNamespace(st=[(262., 274., 0., 0.1)], face=[61.5], H=np.zeros((6, 6)),
                             C=np.zeros((6, 6)), Q=np.zeros((1, 6)), Qm=np.zeros((1, 6)))
        H.G = R.rim(H, pl)
        W = np.array([[2., -1.], [-1., 2.]])
        support = Mixed(H.G, np.zeros((1, 1)), W, np.array([.2]))
        original = support.contact
        def monitor(free, meets):
            return original(np.array([-3.]), np.array([True]))
        o = dict(U=H.m.U, pk=H.ring, give=1., rim=np.zeros((10, 4)))
        with patch.object(support, "contact", side_effect=monitor), patch.object(R.C, "impact", side_effect=[(1500., 1700.), (1600., 1800.)]):
            r = R.stop(H, pl, 142., 36., .22, 0., o, support=support)
        expected = np.linalg.solve(support.A, [3., -.2])
        np.testing.assert_allclose(np.r_[r["N"], r["support_N"]], expected)
        np.testing.assert_allclose(r["bend"], W[:1] @ expected)

    def test_two_different_peak_forces(self):
        H = rigid_wheel()
        pl = SimpleNamespace(st=[(262., 274., 0., 0.1)], face=[61.5], H=np.zeros((6, 6)),
                             C=np.zeros((6, 6)), Q=np.zeros((1, 6)), Qm=np.zeros((1, 6)))
        H.G = R.rim(H, pl)
        o = dict(U=H.m.U, pk=H.ring, give=1., rim=np.zeros((10, 4)))
        with patch.object(R.C, "impact", side_effect=[(1500., 1700.), (1600., 1800.)]):
            r = R.stop(H, pl, 142., 36., .22, 0., o)
        self.assertEqual((r["ground0"], r["ground"]), (1700., 1800.))
        self.assertEqual((r["P0"], r["P"]), (1500., 1600.))
        self.assertAlmostEqual(np.linalg.norm(r["q"][:3]), 1600.)

    def test_combined_rim_load(self):
        # The maximum strain occurs at neither the largest total nor a maximum at any station.
        ring = synthetic_rim()
        N = np.array([[6., 0., 0.], [0., 6., 0.], [0., 0., 20.], [4., 4., 0.]])
        for batch in (1, 3, 24):
            value, _, i = R.peak_strain(ring, N, batch)
            self.assertEqual(i, 3)
            self.assertAlmostEqual(value, 8.)
        # The flange reaction causes pure shear. Both off-diagonal entries enter the bound.
        U = ring.bent(N[2])
        self.assertAlmostEqual(R.strain_bounds(ring, U[:, :, None])[0], math.sqrt(2) * ring.strain(U)[0])

    def test_rim_search_matches_exhaustive(self):
        ring = synthetic_rim()
        N = np.random.default_rng(42).uniform(0, 2, (50, 3))
        N[1] = N[0]
        N[:, 2] *= 8
        values = [ring.strain(ring.bent(n))[0] for n in N]
        value, _, i = R.peak_strain(ring, N)
        self.assertAlmostEqual(value, max(values))
        self.assertAlmostEqual(values[i], value)

    def test_rim_evidence_round_trip(self):
        ring = synthetic_rim()
        record = dict(turn=255, shell="test", M=40., h=.2, y=142., N=np.array([4., 4., .0000123456789]))
        log = io.StringIO()
        with (patch.object(R.calc_ring, "Ring", return_value=ring), patch.object(R.calc_ring, "segments"),
              patch.object(R.calc_ring, "screws"), patch.object(D.C, "built"), patch.object(R, "ROWS", []),
              redirect_stdout(log)):
            self.assertEqual(R.strained(ring, [record]), 1)
        saved = json.loads(log.getvalue().split("critical rim load ")[1])
        np.testing.assert_array_equal(saved["stations"], ring.st)
        np.testing.assert_array_equal(saved["inward_N"], record["N"])
        self.assertEqual(saved["pitch_deg"], 255)
        self.assertAlmostEqual(saved["strain_percent"], 8.)

    def test_batched_frame_against_dense_solve(self):
        # One quadratic tetrahedron in gmsh order, six rigid modes held, over one batch of loads.
        f = D.Frame.__new__(D.Frame)
        f.interface = None
        f.X = tetrahedron()
        T = np.arange(10)[None, :]
        f.el = {"test": T}
        f.free = np.setdiff1d(np.arange(30), [0, 1, 2, 4, 5, 8])
        frame = R.Frame.__new__(R.Frame)
        frame.frame = f
        loads = np.random.default_rng(42).standard_normal((37, 10, 3))
        U, C = frame.response(list(loads), 33)
        K = np.zeros((30, 30))
        for point in D.GAUSS:
            B, J = D.strain(f.X, T, point)
            K += B[0].T @ D.ELAST @ B[0] * J[0] / 24
        force = loads.reshape(37, 30).T
        expected = np.zeros_like(force)
        expected[f.free] = np.linalg.solve(K[np.ix_(f.free, f.free)], force[f.free])
        np.testing.assert_allclose(U.reshape(30, 37), expected, atol=1e-13)
        np.testing.assert_allclose(C, force[:, :33].T @ expected[:, :33], atol=1e-13)


if __name__ == "__main__":
    unittest.main()
