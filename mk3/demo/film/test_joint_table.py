"""Regression for a competing film tools module called arms.py."""
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
import sys
import unittest
from unittest.mock import patch

import joints


class TableChecks(unittest.TestCase):
    def test_controller_not_costumes(self):
        fixed = [0., 0., 0., 1., 0., 0., 0.] * 2
        rec = dict(hz=60, bodies=dict(base=fixed, armF=fixed, armR=fixed))
        expected = float(runpy.run_path(joints.ARM_TABLE)["air"](0., 0.))
        with patch.dict(sys.modules, {"arms": object()}):
            self.assertEqual(joints.air(rec), (expected, 0.))

    def test_table_includes_last_position(self):
        fixed = [0., 0., 0., 1., 0., 0., 0.]
        arm = [0., 0., 0., 0., 0., 1., 0.]
        rec = dict(hz=60, bodies=dict(base=fixed * 2, armF=fixed + arm, armR=fixed * 2))
        with patch.object(joints.runpy, "run_path", return_value={"air": lambda front, rear: 3. - front}):
            gap, when = joints.air(rec)
        self.assertLess(gap, 0)
        self.assertEqual(when, 1. / 60.)

    def test_missing_table_is_not_a_pass(self):
        with patch.object(joints, "ARM_TABLE", "/missing/arms.py"):
            with self.assertRaises(FileNotFoundError):
                joints.air({})


class SampleCoverage(unittest.TestCase):
    def slider(self, x, start=0., end=1.e9):
        robot = joints.Robot.__new__(joints.Robot)
        robot.G = {}
        box = joints.pierce.box
        robot.add("wall", "base", box((-.02, -.04, -.04), (0., .04, .04)))
        robot.add("slider", "armF", box((.013, -.012, -.012), (.03, .012, .012)))
        n = len(x)
        fixed = [0., 0., 0., 1., 0., 0., 0.]
        rec = dict(hz=60, t=list(range(n)), home={}, mast=[0.] * n,
                   bodies=dict(base=fixed * n, armF=sum(([v] + fixed[1:] for v in x), [])))
        return joints.report(rec, robot.ready(), start, end)[0]

    def test_last_sample_and_reversal(self):
        for x in ([0., -.017], [0., 0., -.017], [0., 0., -.017, 0.], [0.] * 29 + [-.017]):
            with self.subTest(x=x):
                row, = self.slider(x)
                self.assertEqual(row[0], "wall / slider")
                self.assertGreater(row[1], joints.LIMIT)
                self.assertLessEqual(row[2], x.index(-.017) / 60.)
                if x[-1] == -.017:
                    self.assertAlmostEqual(row[1], .004, places=6)

    def test_motion_stops_short(self):
        self.assertEqual(self.slider([0., 0., -.012, 0.]), [])

    def test_time_window(self):
        x = [0., 0., -.017, 0.]
        self.assertEqual(self.slider(x, end=1. / 60), [])
        self.assertGreater(self.slider(x, start=1. / 60, end=2. / 60)[0][1], joints.LIMIT)


class TimedPoses(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name, "slide.json")
        fixed = [0., 0., 0., 1., 0., 0., 0.]
        slider = fixed * 2 + [-.017] + fixed[1:]
        self.raw = dict(hz=60, t=[.002, .018, .034], home={}, mast=[0., .001, .005],
                        bodies=dict(base=fixed * 3, armF=slider, armR=fixed * 3),
                        info={}, people=[[], [], []])
        self.path.write_text(json.dumps(self.raw))

    def test_synchronised_bodies_and_mast(self):
        _, data = joints.recordings(self.path)
        raw, film = data["source"], data["film"]
        u = (2 / 60 - .018) / .016
        self.assertEqual(raw["bodies"]["armF"][-7], -.017)
        self.assertEqual(raw["mast"][-1], .005)
        self.assertNotIn("bodies", film)
        self.assertEqual(film["t"][-1], 2 / 60)
        self.assertAlmostEqual(film["B"]["armF"][-1, 0], -.017 * u)
        self.assertAlmostEqual(film["mast"][-1], .001 + .004 * u)
        robot = joints.Robot.__new__(joints.Robot)
        robot.G = {}
        box = joints.pierce.box
        robot.add("wall", "base", box((-.02, -.04, -.04), (0., .04, .04)))
        robot.add("slider", "armF", box((.013, -.012, -.012), (.03, .012, .012)))
        with redirect_stdout(io.StringIO()):
            a = joints.measure(self.path, "source", raw, robot)
            b = joints.measure(self.path, "film", film, robot)
        self.assertEqual(a["bad"][0], ("wall / slider", .004, .034))
        self.assertEqual(b["bad"][0], ("wall / slider", round(.017 * u - .013, 5), round(2 / 60, 6)))
        self.assertEqual(a["samples"], b["samples"])

    def test_air_uses_selected_clock(self):
        self.raw["bodies"]["armF"][-4:] = [0., 0., 1., 0.]
        self.path.write_text(json.dumps(self.raw))
        _, data = joints.recordings(self.path)
        with patch.object(joints.runpy, "run_path", return_value={"air": lambda front, rear: 3. - front}):
            self.assertLess(joints.air(data["source"])[0], joints.air(data["film"])[0])

    def test_reject_replacement_and_non_increasing_times(self):
        with patch.object(joints.FS, "sha", side_effect=["old", "new"]):
            with self.assertRaisesRegex(ValueError, "changed"):
                joints.recordings(self.path)
        self.raw["t"][-1] = self.raw["t"][-2]
        self.path.write_text(json.dumps(self.raw))
        with self.assertRaisesRegex(ValueError, "sample times"):
            joints.recordings(self.path)


if __name__ == "__main__":
    unittest.main()
