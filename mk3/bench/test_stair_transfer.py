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

    def test_retreat_and_datum_are_separate_from_frozen_control(self):
        with tempfile.TemporaryDirectory() as work:
            folder = Path(work)
            frozen = (transfer.FROZEN / "ctlb.py").read_bytes()
            rear = transfer.build(folder / "rear")
            guard = transfer.build(folder / "guard", retreat=True)
            pitch = transfer.build(folder / "pitch", pitch=True)
            self.assertNotIn("_retreat_tip", (pitch / "ctlb.py").read_text())
            datum = transfer.build(folder / "datum", datum=True)
            self.assertEqual((rear / "ctlb.py").read_bytes(), frozen)
            for name in ("ctl.py", "roll.py", "tables/cma1.npy"):
                for option in (guard, pitch, datum):
                    self.assertEqual((option / name).read_bytes(), (rear / name).read_bytes())
            self.assertNotIn("mem[72]", (guard / "ctlb.py").read_text())
            self.assertIn("mem[72]", (datum / "ctlb.py").read_text())
            with self.assertRaises(ValueError):
                transfer.build(folder / "bad", reference=True, datum=True)
            self.assertEqual((transfer.FROZEN / "ctlb.py").read_bytes(), frozen)

    def test_front_descent_sign(self):
        # The front joint rotates in the opposite sense to positive chassis pitch.
        for phi, q, omega, vz in ((.8, 3.9, -3.3, .15), (.4, 3.55, .4, -.1)):
            a = math.radians(154.4) - q + phi
            rate = omega + (vz + .185*math.cos(phi)*omega + .8)/(.4*math.cos(a))

            def height(t):
                return vz*t+.185*math.sin(phi+omega*t)+.4*math.sin(a+(omega-rate)*t)

            self.assertAlmostEqual((height(1e-6)-height(-1e-6))/2e-6, -.8, places=8)

    def test_pitch_offset_from_common_plane(self):
        # Pitch errors change inferred height by minus the horizontal lever.
        for phi in (.1, .35, .55):
            a = math.asin((.04 - .2945 + .185*math.sin(phi))/.4)
            for bias in (-.017, .017):
                measured, angle = phi+bias, a-bias
                gap = .2945-.185*math.sin(measured)+.4*math.sin(angle)-.04
                lever = .185*math.cos(measured)+.4*math.cos(angle)
                self.assertLess(abs(-gap/lever-bias), .0002)

    def test_retreat_guard_only_limits_downward_torque(self):
        import os
        import subprocess
        with tempfile.TemporaryDirectory() as work:
            folder = transfer.build(Path(work) / "guard", retreat=True)
            # Import the built controller in isolation. Disable JIT for this algebra test.
            code = """
import sys
sys.path.insert(0, 'mk3')
import numpy as np
import ctlb as c
s, mem, tau = np.zeros(19), np.zeros(110), np.array([3., 4., 120., 5.])
s[6], s[7], s[12] = .8, -3.3, c.QMAX-.02
mem[0], mem[2] = 1., 2.
c._retreat_tip(s, mem, tau)
np.testing.assert_equal(tau, [3,4,120,5])
mem[12] = 1.
a, _, _, v, gravity = c.arms(s)[:5]
assert v < -.8
c._retreat_tip(s, mem, tau)
expected = np.clip(gravity+8*(v+.8)/(c.L*np.cos(a)), -50., 40.)
np.testing.assert_allclose(tau, [3,4,expected,5])
tau[2] = -70.
c._retreat_tip(s, mem, tau)
np.testing.assert_equal(tau, [3,4,-70,5])
"""
            subprocess.run([sys.executable, "-c", code], cwd=folder, check=True,
                           env=dict(os.environ, NUMBA_DISABLE_JIT="1"))
