import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stair_transfer as transfer


class Transfer(unittest.TestCase):
    def test_isolation(self):
        with tempfile.TemporaryDirectory() as work:
            a = transfer.build(Path(work) / "base", True)
            b = transfer.build(Path(work) / "trial")
            self.assertEqual((a / "roll.py").read_bytes(), (b / "roll.py").read_bytes())
            self.assertEqual((a / "ctl.py").read_bytes(), (transfer.FROZEN / "ctl.py").read_bytes())
            self.assertEqual((b / "ctl.py").read_text().count("rl-lead-trx"), 2)
            with self.assertRaises(FileExistsError):
                transfer.build(a)

    def test_rear_tip_jacobian(self):
        for phi, q, omega, dq in ((.8, 2.3, .7, 1.8), (.2, 3.2, -.4, -.1), (.5, 2.8, 0., -2.)):
            v, pivot, arm = .51, .185, .4
            angle = math.radians(154.4)-q-phi

            def tip(t):
                return v*t - pivot*math.cos(phi+t*omega) - arm*math.cos(angle-t*(dq+omega))

            exact = v + pivot*math.sin(phi)*omega - arm*math.sin(angle)*(dq+omega)
            self.assertAlmostEqual((tip(1.e-6)-tip(-1.e-6))/2.e-6, exact, places=8)
