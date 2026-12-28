"""Small FCL scenes with real plungers and plane-ended plate coupons. No FE solve."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import calc_plate as P
from calc_plate import A, W


class NearPlate(unittest.TestCase):
    def setUp(self):
        errors = patch.dict(W.ERR)
        errors.start()
        self.addCleanup(errors.stop)
        self.plates, self.arms, self.parts, self.mass = {}, {}, {}, {}
        self.base, self.mast, self.ok = [], [], set()
        for sd in (-1, 1):
            # The curved rim makes the initial surface genuinely coarse. The
            # plungers face the plane, well inside the rim in both orientations.
            shape = P.cyl(24, (sd * 116, sd * 60, 33), (sd * 116, sd * 65, 33))
            plate = W.Body(A.NEAR[sd], *W.surface(shape, .6), shape=shape)
            self.assertGreater(plate.err, W.TOL)
            self.plates[sd] = plate
            self.base.append(plate)
            self.arms[sd] = []
            for d in (64, 76):
                shape = A.plunger(d).moved(A.at(sd))
                name = f"plunger_{A.TAG[sd]}_{d}"
                self.arms[sd].append(W.Body(name, *W.surface(shape, W.TOL), shape=shape))
                self.parts[name] = SimpleNamespace(shape=shape, body=f"arm{A.TAG[sd]}")
                self.mass[name] = 1.
            guard = P.cyl(24, (sd * 116, sd * 66, 33), (sd * 116, sd * 67, 33))
            self.mast.append(W.Body(f"guard{sd}", *W.surface(guard, .6), shape=guard))
            self.ok.add(frozenset((self.arms[sd][0].name, f"guard{sd}")))
        self.all = self.arms, self.base, [], {-1: [], 1: []}, self.mast, self.ok
        # A known rigid translation for the first load on the far plate.
        self.pl = SimpleNamespace(P=np.indices((4, 4, 4)).reshape(3, -1).T, U=np.zeros((6, 64, 3)))
        self.pl.U[0, :, 1] = .125

    def scene(self, sd):
        return P.Scene(self.pl, sd, self.all, self.parts, self.mass)

    def test_only_the_stationary_plate_is_refined_before_pruning(self):
        region = W.Body.region
        for sd in (-1, 1):
            with self.subTest(sd=sd):
                seen = {}
                def record(body, pivot):
                    seen[body.name] = body
                    return region(body, pivot)
                original = self.plates[sd]
                with patch.object(W.Body, "region", record), patch.object(W, "tri", wraps=W.tri) as tri:
                    scene = self.scene(sd)
                tri.assert_called_once()
                self.assertIsNot(tri.call_args.args[0], original.shape)
                self.assertEqual(tri.call_args.args[1], W.TOL)
                near, far = scene.N[A.NEAR[sd]], scene.N[A.FAR[sd]]
                self.assertIs(seen[near.name], near)
                self.assertEqual(near.err, W.TOL)
                self.assertGreater(len(near.V), len(original.V))
                self.assertEqual(near.y, (-65., -60.))
                self.assertIsNotNone(original.shape)
                self.assertEqual(W.ERR[near.name], original.err)
                self.assertEqual(set(scene.N), {b.name for b in self.base + self.mast})
                for b in self.base + self.mast:
                    if b is not original:
                        np.testing.assert_array_equal(scene.N[b.name].V, b.V * (-sd, -sd, 1))
                        self.assertEqual(scene.N[b.name].err, b.err)
                v = np.eye(6)[0]
                self.assertEqual(scene.moves(near.name, v), 0.)
                self.assertIs(scene.bent(near, v), near)
                np.testing.assert_allclose(scene.bent(far, v).V, far.V + (0., .125, 0.))
                expected = {(a.name, near) for a in scene.arm}
                expected.add((scene.arm[1].name, scene.N[f"guard{sd}"]))
                self.assertEqual({(a.name, b) for a, b in scene.pairs}, expected)

    def test_prescribed_approach_passes_then_fails(self):
        for sd in (-1, 1):
            scene = self.scene(sd)
            tag = (P.S.STOW_DEG, 0., 0., -1)
            scene.loads = lambda _: [(None, None, tag, None)]
            for delta in (.18, .32):
                with self.subTest(sd=sd, delta=delta):
                    def move(X):
                        return np.broadcast_to((0., -delta, 0.), X.shape)
                    scene.bend = lambda *_: (np.zeros(6), np.zeros(3), np.eye(3), np.zeros(3), move, 0.)
                    _, rows = scene.worst(P.STOWED, P.K_TILT)
                    self.assertEqual(len(rows), 2)
                    for d, d0, _, name, support in rows:
                        arm = next(a for a in scene.arm if a.name == name)
                        self.assertEqual(support, A.NEAR[sd])
                        self.assertAlmostEqual(d0, 60 + arm.y[0] - arm.err - W.TOL, places=6)
                        self.assertAlmostEqual(d, d0 - delta, places=6)
                        self.assertEqual(d >= P.ROOM[P.STOWED], delta == .18)

    def test_keep_a_better_bound_without_a_solid(self):
        b = self.plates[1]
        b.set_mesh(*W.tri(b.shape.copy(), W.TOL / 2), W.TOL / 2)
        b.shape = None
        with patch.object(W, "tri", side_effect=AssertionError):
            self.assertEqual(self.scene(1).N[b.name].err, W.TOL / 2)

    def test_no_silent_fallback(self):
        with patch.object(W, "tri", side_effect=RuntimeError("triangulation failed")):
            with self.assertRaisesRegex(RuntimeError, "triangulation failed"):
                self.scene(1)
        self.plates[-1].shape = None
        with self.assertRaisesRegex(RuntimeError, "plate_R"):
            self.scene(-1)

    def test_missing_or_duplicate_plate(self):
        self.base.remove(self.plates[1])
        with self.assertRaisesRegex(RuntimeError, "plate_L"):
            self.scene(1)
        self.base.extend([self.plates[1]] * 2)
        with self.assertRaisesRegex(RuntimeError, "plate_L"):
            self.scene(1)

    def test_unusable_allowance(self):
        for err in (np.nan, np.inf, -.1):
            self.plates[1].err = err
            with self.subTest(err=err), self.assertRaisesRegex(RuntimeError, "plate_L"):
                self.scene(1)

    def test_stationarity_is_required(self):
        self.ok.add(frozenset(A.NEAR.values()))
        with self.assertRaisesRegex(RuntimeError, "plate_R"):
            self.scene(-1)
