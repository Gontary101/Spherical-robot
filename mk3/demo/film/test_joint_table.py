"""Regression for a competing film tools module called arms.py."""
import runpy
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

    def test_missing_table_is_not_a_pass(self):
        with patch.object(joints, "ARM_TABLE", "/missing/arms.py"):
            with self.assertRaises(FileNotFoundError):
                joints.air({})


if __name__ == "__main__":
    unittest.main()
