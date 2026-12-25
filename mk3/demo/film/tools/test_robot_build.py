"""Regression cases for a descending subassembly and the fixed shop floor."""

import importlib.util
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import pierce
import robot_build as rb


def fixture():
    """A shell rides a descending subassembly, then leaves for the floor."""
    import fcl

    b = rb.Build.__new__(rb.Build)
    b.fcl = fcl
    b.J = {}
    b.L = {"pieces": {}}
    b.riders = {}
    b.soft = set()
    b.wire = {}
    b.Q = {"robot": True, "carrier": True}
    b.list = {
        "robot": [("carrier", {"how": "slide"})],
        "carrier": [("shell", {"how": "slide"})],
    }
    b.tri = {"shell": pierce.box((-0.04, -0.04, -0.29), (0.04, 0.04, -0.21))}
    b.mid = {"shell": np.array([0.0, 0.0, -0.25])}
    b.rad = {"shell": 0.07}
    b.body = {"shell": "wheelL"}
    b.plan = {
        "z0": 0.29,
        "units": {
            "carrier": {
                "in": "robot",
                "t": 2.0,
                "T": 1.0,
                "dir": [0, 0, -1],
                "stop": 1,
                "L": 1.3,
                "at": [1.0, 0.5, 0.7],
                "by": [0, 0, -0.35],
            }
        },
        "pieces": {
            "shell": {
                "in": "carrier",
                "body": "wheelL",
                "mid": [0, 0, -0.25],
                "t": 4.0,
                "T": 1.0,
                "dir": [0, 1, 0],
                "k": 2.0,
                "s": 0.3,
                "L": 0.08,
                "floor": [1.0, 1.0, 0.04],
                "H": 0.25,
                "q": [1.0, 0.0, 0.0, 0.0],
            }
        },
    }
    return b


class UnitFloor(unittest.TestCase):
    def test_group_releases_laterally_before_descending(self):
        plan = dict(
            units={"deck": {"in": "robot", "t": 11.737, "T": .96,
                            "dir": [0., 0., -1.], "L": .1505,
                            "at": [.0516, -.2912, .6095]}},
            z0=.315,
            pieces={n: {"in": u, "body": "base"} for n, u in (
                ("deck", "deck"), ("imu", "deck"), ("plate", "robot"))},
        )
        old = rb.ways(plan)
        first = [[0., 1., 0.], 19.1]
        rb.release_unit(plan, "deck", first)
        changed = {n for n, key in rb.ways(plan).items() if old[n] != key}
        self.assertEqual(changed, {"imu", "deck"})
        t = np.linspace(11.61, 11.737, 120)
        p = rb.frame(plan, "deck", t)
        np.testing.assert_allclose(p[:, 2], rb.LIFT)
        np.testing.assert_allclose(p[:, 0], 0.)
        self.assertTrue(np.all(np.diff(p[:, 1]) >= -1e-14))
        np.testing.assert_allclose(p[[0, -1], 1], [0., .0191], atol=1e-14)
        np.testing.assert_allclose(rb.pose(plan, "imu", t)[0], p)
        self.assertLess(rb.frame(plan, "deck", np.array([11.8]))[0, 2], rb.LIFT)
        final = rb.frame(plan, "deck", np.array([15.]))[0]
        np.testing.assert_allclose(final, plan["units"]["deck"]["at"])
        # A second search candidate rewrites the same virtual parent.
        plan["units"]["deck"].update({"in": "robot", "t": 12.})
        rb.release_unit(plan, "deck", first)
        self.assertEqual(len(plan["units"]), 2)
        np.testing.assert_allclose(rb.frame(plan, "deck", t)[:, 1], 0.)

    def test_release_needs_a_stationary_parent(self):
        plan = {"units": {"deck": {"in": "robot", "t": 1.15}}}
        with self.assertRaisesRegex(ValueError, "at rest"):
            rb.release_unit(plan, "deck", [[0., 1., 0.], 19.1])

    def test_limit_with_continuation(self):
        motion = {"stop": 1, "dir": [0.25405, 0.0, -0.96719], "L": 0.3317}
        L = rb.unit_stroke(motion, 0.225865)
        self.assertAlmostEqual(L, 0.1585)
        x = np.linspace(0, 1, 4097)
        z = 0.225865 + L * motion["dir"][2] * rb.along(x, 2.0, 0.3, True) / rb.go(0.6)
        self.assertGreaterEqual(float(z.min()), 0.02)
        self.assertEqual(rb.unit_stroke(motion, 1.0), motion["L"])
        self.assertEqual(rb.unit_stroke(motion | {"dir": [0, 0, 1]}, 0.1), motion["L"])

    def test_move_forward_before_descending(self):
        delta = np.array([-0.3652, -0.2353, -0.694])
        bends = np.asarray(rb.high_bends(delta))
        self.assertIn([-0.2942, -0.1896, 0.1], bends.tolist())
        self.assertTrue(np.all(bends[:, 2] > 0))
        self.assertTrue(np.all((bends[:, :2] @ delta[:2]) > 0))
        self.assertEqual(rb.high_bends(-delta), [])
        self.assertEqual(rb.high_bends([0, 0, -0.7]), [])

    def test_wait_for_obstruction_on_same_axis(self):
        shim = {
            "in": "axle",
            "t": 14.752,
            "s": 0.3,
            "T": 0.879,
            "dir": [0, 1, 0],
        }
        drive = {"in": "axle", "t": 14.897, "dir": [0, 1, 0]}
        self.assertEqual(rb.release_wait(shim, drive, 14.77), 0.23)
        self.assertEqual(rb.release_wait(shim, drive, 13.194), 0)
        self.assertEqual(rb.release_wait(shim, drive | {"in": "other"}, 14.77), 0)
        self.assertEqual(rb.release_wait(shim, drive | {"dir": [0, -1, 0]}, 14.77), 0)
        self.assertEqual(rb.release_wait(shim, None, 14.77), 0)

    def test_prior_hit_needs_both_original_paths(self):
        plan = {
            "z0": 0.3,
            "units": {"carrier": {"in": "robot", "t": 2.0}},
            "pieces": {
                "shim": {"in": "carrier", "t": 4.0},
                "plate": {"in": "robot", "t": 5.0},
            },
        }
        original = rb.ways(plan)
        faults = [(2.6, "plate", "shim")]
        self.assertEqual(rb.prior_hit(plan, "shim", faults, original), (2.6, "plate"))
        plan["units"]["carrier"]["by"] = [0, 0, 0.4]
        self.assertIsNone(rb.prior_hit(plan, "shim", faults, original))
        del plan["units"]["carrier"]["by"]
        plan["pieces"]["plate"]["t"] = 2.0
        self.assertIsNone(rb.prior_hit(plan, "shim", faults, original))
        plan["pieces"]["plate"]["lock"] = {"of": "drawer"}
        self.assertIsNone(rb.prior_hit(plan, "shim", faults, rb.ways(plan)))
        self.assertIsNone(
            rb.prior_hit(plan, "shim", [(3.9, "shim", "floor~")], rb.ways(plan))
        )

    @unittest.skipUnless(
        importlib.util.find_spec("fcl"), "python-fcl is needed for path planning"
    )
    def test_open_arm_grid_matches_proof_precision(self):
        b = fixture()
        b.plan["pieces"]["shell"]["body"] = "armF"
        world = rb.World(b, T=2.0, precise=True)
        p, q = b.where(b.plan, "shell", world.r)
        np.testing.assert_array_equal(world.p[0], p)
        np.testing.assert_array_equal(world.q[0], q)
        # The arm has stopped. A float32 round trip would give nonzero
        # angular speed to two bodies fixed together in this pose.
        static = world.q[0, world.r > 1.2]
        con = np.array([1.0, -1.0, -1.0, -1.0])
        relative = rb.qmul(static * con, static)
        increments = 2 * np.arccos(
            np.clip(np.abs((relative[1:] * relative[:-1]).sum(1)), 0, 1)
        )
        self.assertLess(float(increments.max()) * b.rad["shell"], 1e-7)

    @unittest.skipUnless(
        importlib.util.find_spec("fcl"), "python-fcl is needed for path planning"
    )
    def test_mend_unit_not_floor(self):
        b = fixture()
        grid = np.linspace(2.0, 3.0, 1001)

        def low():
            path = rb.frame(b.plan, "carrier", grid)
            return float(path[:, 2].min()) - 0.29

        self.assertLess(low(), -0.3)
        move = b.plan["units"]["carrier"].copy()
        self.assertEqual(rb.schedule(b, faults=[(2.6, "shell", "floor~")]), [])
        self.assertGreater(low(), 0.0199)
        for key in ("dir", "t", "T", "at"):
            self.assertEqual(move[key], b.plan["units"]["carrier"][key])

    @unittest.skipUnless(
        importlib.util.find_spec("fcl"), "python-fcl is needed for path planning"
    )
    def test_unrepairable_floor_fault_remains(self):
        b = fixture()
        b.plan["z0"] = 0.28
        self.assertEqual(rb.schedule(b, faults=[(0.0, "shell", "floor~")]), ["shell"])

    @unittest.skipUnless(
        importlib.util.find_spec("fcl"), "python-fcl is needed for path planning"
    )
    def test_strided_proof_is_independent_of_partition(self):
        b = fixture()
        b.plan["end"] = 3.0
        b.bvh, b.fits, b.give, b.snap, b.links = {}, {}, {}, {}, set()
        # A fixed box in the way of the shell produces a real FCL crossing.
        for n, x in (("block", 0.0), ("aside", 0.4)):
            b.tri[n] = pierce.box((x - 0.04, -0.04, -0.6), (x + 0.04, 0.04, -0.52))
            b.mid[n] = np.array([x, 0.0, -0.56])
            b.rad[n] = 0.07
            b.body[n] = "base"
            b.plan["pieces"][n] = {"in": "robot", "body": "base"}

        def result(shares, only):
            rows = [
                rb.check(b, b.plan, share=(i, shares), only=only) for i in range(shares)
            ]
            return (
                sorted(fault for faults, _, _, _ in rows for fault in faults),
                sum(row[1] for row in rows),
                sum(row[2] for row in rows),
                sorted(hit for *_, hits in rows for hit in hits),
            )

        for only in (None, {"block"}):
            whole = result(1, only)
            self.assertTrue(whole[0])
            self.assertEqual(whole, result(2, only))
            self.assertEqual(whole, result(24, only))


class ProofAssembly(unittest.TestCase):
    def test_partial_work_cannot_substitute_for_a_full_run(self):
        rows = [dict(share=rb.share_stamp(i, 2, {"mast", "plate"})) for i in range(2)]
        rb.check_shares(rows, {"plate", "mast"})
        for scope in ({"plate"}, None, set()):
            with self.assertRaises(SystemExit):
                rb.check_shares(rows, scope)

    def test_missing_and_duplicate_shares_fail(self):
        rows = [dict(share=rb.share_stamp(i, 2, None)) for i in range(2)]
        rb.check_shares(rows, None)
        for incomplete in ([], rows[:1], rows[:1] * 2, [rows[0], {}]):
            with self.assertRaises(SystemExit):
                rb.check_shares(incomplete, None)

    def test_invalid_partition_fails_before_building(self):
        for args in ((.0015, 0), (.0015, 2, -1, 2), (.0015, 1, 2, 2), (0., 1)):
            with self.assertRaises(SystemExit):
                rb.prove(*args)


if __name__ == "__main__":
    unittest.main()
