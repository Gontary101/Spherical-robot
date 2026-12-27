"""Known-answer checks of the plate load transfer and the tetrahedral mesh. No physical tests."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import gmsh
import numpy as np

import calc_plate as P


class Resources(unittest.TestCase):
    def test_scheduled_cores(self):
        with patch.object(P.os, "cpu_count", return_value=64), patch.dict(P.os.environ, JOBS="2"):
            self.assertEqual(P.workers(), 2)
            self.assertEqual(P.workers(3), 3)
            P.os.environ.pop("JOBS")
            self.assertEqual(P.workers(), 32)
        with patch.dict(P.os.environ, JOBS="0"):
            with self.assertRaises(ValueError):
                P.workers()

    def test_same_task_order_with_one_or_two_workers(self):
        keys = [5, 7, 3, 10, 4]
        for n in (1, 2):
            self.assertEqual(list(P.spread(lambda x: x*x, keys, procs=n)), [x*x for x in keys])


class BearingTest(unittest.TestCase):
    def setUp(self):
        self.table = json.loads(Path(P.__file__).with_name("tilt.json").read_text())

    def test_complete_table(self):
        self.assertEqual(P.bearing_errors(self.table), [])

    def test_missing_and_old_cases(self):
        del self.table["LC8"]
        self.table["LC7"][1] = 80.
        self.assertEqual(P.bearing_errors(self.table), ["LC7", "LC8"])

    def test_nonfinite_or_inconsistent(self):
        self.table["slab A"][5] = float("nan")
        self.table["slab B"][2] -= 50.
        self.table["slab C"][3] *= -1.
        self.assertEqual(P.bearing_errors(self.table), ["slab A", "slab B", "slab C"])


class RingTest(unittest.TestCase):
    def setUp(self):
        # Uneven sampling, deliberately no diametrically opposed pairs.
        a = np.array([0., .05, .2, .4, 1.8, 2.45, 3.8, 4.1, 5.2])
        self.r = 50 * np.stack((np.cos(a), np.zeros_like(a), np.sin(a)), axis=1)
        self.fit, self.loads = P.ring_modes(self.r)

    def test_six_unit_loads(self):
        w = [P.on_ring(f, self.r + P.C0) for f in self.loads]
        np.testing.assert_allclose(w, np.eye(6), atol=2e-12)

    def test_virtual_work(self):
        wrench = np.array([300., -90., 42., 67., 98., -59.])
        load = np.einsum("i,ijk->jk", wrench, self.loads)
        disp = np.random.default_rng(42).normal(size=self.r.shape)
        shift = self.fit @ disp.ravel()
        work = wrench[:3] @ shift[:3] + 1000 * (wrench[3:] @ shift[3:])
        self.assertAlmostEqual(work, np.sum(load * disp), places=9)

    def test_rigid_motion(self):
        x = np.array([2., .4, 1., .012, -.003, .005])
        disp = x[:3] + np.cross(x[3:], self.r)
        np.testing.assert_allclose(self.fit @ disp.ravel(), x, atol=1e-12)

    def test_collinear_is_not_a_ring(self):
        with self.assertRaises(ValueError):
            P.ring_modes(np.array([[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]]))


class BentPlateTest(unittest.TestCase):
    """Exercise the real FCL filters with a prescribed, easily checked displacement."""

    def setUp(self):
        def tetra(name, x):
            vertices = np.vstack((np.zeros(3), np.eye(3))) + [x, 0., 0.]
            faces = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], dtype=np.int32)
            return P.W.Body(name, vertices, faces, .02)

        errors = patch.dict(P.W.ERR)
        errors.start()
        self.addCleanup(errors.stop)
        s = self.scene = P.Scene.__new__(P.Scene)
        a, t = tetra("arm", 0.), tetra("tip", -.25)
        b, fixed, far = tetra("plate", 3.), tetra("fixed", 3.5), tetra("outside", 25.)
        w, r = tetra("shaft", 0.), tetra("screw", -.5)
        s.arm, s.N, s.far = [a, t], {p.name: p for p in (b, fixed, far)}, b.name
        s.pairs = [(a, b), (a, fixed), (t, b), (t, far)]
        s.wheels = [(P.W.dist(p, P.fcl.Transform(), b), p, b) for p in (w, r)]
        s.U = s.few = {b.name: np.zeros((6, len(b.V), 3))}
        s.U[b.name][0, :, 0] = -1.
        self.parts = a, t, b, fixed, far, w, r

    @staticmethod
    def load(f, angle=0.):
        return np.array([f, 0., 0.]), P.C0, (angle, f), 1.

    @staticmethod
    def bend(F, at, q, length, k, play=P.PLAY):
        d = F[0] * (P.M_TEST * 1000 / k + .6 * play)
        v = np.array([d, 0., 0., 0., 0., 0.])
        return v, v[:3], np.eye(3), np.zeros(3), lambda x: np.tile(v[:3], (len(x), 1)), 2 * d

    def test_worst_matches_independent_distances_and_keeps_meshes(self):
        s = self.scene
        s.loads = lambda _: [self.load(10.), self.load(30.)]
        s.bend = self.bend
        vertices = [p.V.copy() for p in self.parts]
        with patch.object(P.W, "Body", wraps=P.W.Body) as bodies, patch.object(P.W, "dist", wraps=P.W.dist) as dist:
            big, pairs = s.worst("LC5", P.K_TILT)
        d = 30. * (P.M_TEST * 1000 / P.K_TILT + .6 * P.PLAY)
        np.testing.assert_allclose(big, [1.1 * d, d, d, 2 * d])
        expected = [("arm", "plate", 2., 2), ("arm", "fixed", 2.5, 1), ("tip", "plate", 2.25, 2),
                    ("shaft", "plate", 2., 1), ("screw", "plate", 2.5, 1)]
        got = {(a, b): (gap, free, tag) for gap, free, tag, a, b in pairs}
        self.assertEqual(len(pairs), len(expected))
        for a, b, initial, factor in expected:
            gap, free, tag = got[a, b]
            self.assertEqual(tag, (0., 30.))
            self.assertAlmostEqual(free, initial - .04)
            self.assertAlmostEqual(gap, initial - .04 - factor * d)
        # One free pass per angle, then every active pair at both loads.
        order = [(call.args[0].name, call.args[2].name) for call in dist.call_args_list]
        self.assertEqual(order, [(a.name, b.name) for a, b in s.pairs] + [(a, b) for a, b, _, _ in expected] * 2)
        self.assertCountEqual([c.args[0] for c in bodies.call_args_list], ["arm", "tip", "plate"] * 2)
        for part, original in zip(self.parts, vertices):
            np.testing.assert_array_equal(part.V, original)

    def test_very_small_motion_keeps_support_and_skips_wheels(self):
        s = self.scene
        s.loads = lambda _: [self.load(.5)]
        s.bend = self.bend
        with patch.object(P.W, "Body", wraps=P.W.Body) as bodies:
            _, pairs = s.worst("LC5", P.K_TILT)
        self.assertCountEqual([c.args[0] for c in bodies.call_args_list], ["arm", "tip"])
        self.assertEqual(len(pairs), 3)
        self.assertTrue(all(a in ("arm", "tip") for _, _, _, a, _ in pairs))

    def test_touch_recomputes_each_load_stiffness_and_play(self):
        s = self.scene
        # The third load would touch much sooner, but has a different angle.
        s.loads = lambda _: [self.load(10.), self.load(30.), self.load(90., 5.)]
        s.bend = self.bend
        with patch.object(P.W, "dist", wraps=P.W.dist) as dist:
            result = s.touch("LC5", (0., 30.), "arm", "plate")
        self.assertEqual(dist.call_count, 2 * 8 * 2)
        elastic = P.M_TEST * 1000 / P.K_TILT
        critical = (2. - .04) / (2 * 30.)
        step = (.06 - P.PLAY - elastic) / 2**8
        for key, threshold in (("softer", critical + .4 * P.PLAY), ("more play", (critical - .4 * elastic) / .6)):
            self.assertLessEqual(result[key], threshold)
            self.assertLess(threshold - result[key], step)

    def test_load_coverage(self):
        s = self.scene
        s.l, s.m, s.c = 278., 1.1, np.array([0., -33., 0.])
        total = 0
        for side, landing in ((-1, 1512), (1, 672)):
            s.sd = side
            counts = {n: sum(1 for _ in s.loads(n)) for n in (*P.CASES, P.MOVING, P.STOWED)}
            self.assertEqual(counts, {"LC5": 224, "LC7": 336, "LC7b": 336, "LC8": landing, "slab A": 336,
                                      "slab B": 336, "slab C": 336, P.MOVING: 232, P.STOWED: 8})
            total += sum(counts.values()) * 2  # K_TILT and K_LOW
        self.assertEqual(total, 12944)


class MeshTest(unittest.TestCase):
    def test_box_volume_and_ccx_order(self):
        plate = P.Plate.__new__(P.Plate)
        with tempfile.TemporaryDirectory() as tmp:
            ids, T = plate.mesh(P.box(0, 10, 0, 6, 0, 4), 2., tmp)
        self.assertFalse(gmsh.isInitialized())
        X = plate.P[np.searchsorted(ids, T)]
        corners = X[:, :4]
        det = np.linalg.det(corners[:, 1:] - corners[:, :1])
        self.assertTrue((det > 0).all())
        self.assertAlmostEqual(det.sum() / 6, 240.)
        for k, (a, b) in enumerate(((0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)), 4):
            np.testing.assert_allclose(X[:, k], .5 * (X[:, a] + X[:, b]), atol=1e-9)


if __name__ == "__main__":
    unittest.main()
