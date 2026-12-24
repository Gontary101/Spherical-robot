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

    def test_support_guard(self):
        import os
        import subprocess
        with tempfile.TemporaryDirectory() as work:
            folder = transfer.build(Path(work) / "support", support=True)
            with self.assertRaises(ValueError):
                transfer.build(Path(work) / "conflict", support=True, datum=True)
            code = """
import sys
sys.path.insert(0, 'mk3')
import numpy as np
import ctlb as c

s, m = np.zeros(19), np.zeros(110)
s[2] = .42
s[12:14] = c.STOW
X, H = np.array([0.,1.,1.35,1.67]), np.array([0.,.125,.25,.38])
m[:4] = [1,2,2,2]
tau = np.array([1.,2.,32.,23.])
c._reach(s,m,H,3,.002,tau)
assert m[73]>0.
s[0] -= .004
c._reach(s,m,H,3,.002,tau)
np.testing.assert_equal(tau,[1,2,32,23])
s[0] -= .036
c._reach(s,m,H,3,.002,tau)
np.testing.assert_allclose(tau,[1,2,32-50*c.L,23+50*c.L])
tau[2:] = [-110.,119.]
c._reach(s,m,H,3,.002,tau)
np.testing.assert_equal(tau,[1,2,-120,120])
m[12] = 1.
c._reach(s,m,H,3,.002,tau)
assert m[73]==0.
m[12] = 0.
s[0] += .2
c._reach(s,m,H,3,.002,tau)
assert m[75]==0.
m[1]=3
c._reach(s,m,H,3,.002,tau)
assert m[73]==0.

m[:4]=[0,1,0,1]
s[0],s[2],s[7]=.73,.30,-.85
tau[2:]=[0.,3.]
for run,height in [(.32,.25),(.35,.26),(.32,.26)]:
    c._landing(s,m,tau,np.array([0.,1.,1.+run]),np.array([0.,.125,height]),2)
    np.testing.assert_equal(tau,[1,2,0,3])
c._landing(s,m,tau,X,H,3)
a,_,_,v,g=c.arms(s)[:5]
np.testing.assert_allclose(tau,[1,2,g+16*(v+.2)/(c.L*np.cos(a)),3])
tau[2]=-70.
c._landing(s,m,tau,X,H,3)
assert tau[2]==-70.
tau[2]=0.
m[2]=2.
c._landing(s,m,tau,X,H,3)
assert tau[2]==0.
"""
            subprocess.run([sys.executable, "-c", code], cwd=folder, check=True,
                           env=dict(os.environ, NUMBA_DISABLE_JIT="1"))

    def test_reach_rate(self):
        for phi, omega, vx, vz in ((.1, 1., .3, .2), (.7, -.5, .15, .12), (.45, 0., -.2, -.4)):
            def reach(t):
                p = phi + t*omega
                h = .12 + t*vz + .185*math.sin(p)
                return vx*t + .185*math.cos(p) + math.sqrt(.4**2-h**2)

            h = .12 + .185*math.sin(phi)
            speed = vx - .185*math.sin(phi)*omega - h*(vz + .185*math.cos(phi)*omega)/math.sqrt(.4**2-h**2)
            self.assertAlmostEqual((reach(1.e-6)-reach(-1.e-6))/2.e-6, speed, places=8)

    def test_surveyed_campaign_inputs(self):
        from hashlib import sha256
        import stair_campaign as campaign

        self.assertEqual(sha256(campaign.MASS.read_bytes()).hexdigest(), campaign.MASS_DIGEST)
        ids = campaign.PANELS
        self.assertEqual(len(set(ids["paired"])), 628)
        self.assertEqual(len(set(ids["holdout"])), 200)
        self.assertTrue(set(ids["paired"]).isdisjoint(ids["holdout"]))
        self.assertEqual(set(ids["targets"]) - set(ids["paired"]), {30387})
