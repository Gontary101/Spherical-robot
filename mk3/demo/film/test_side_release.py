"""Physical initial conditions for the simulated self-righting shot. No measurements on hardware."""
import math
import unittest

import mujoco
import numpy as np

import takes


class SideRelease(unittest.TestCase):
    def test_support_of_rolled_wheel(self):
        # A horizontal floor and a distant object already in contact. The latter must not
        # affect the computed release height. The support function of a convex hull is
        # the maximum projection of its vertices. Here that projection is along -z.
        world = '<body pos="5 5 0.099"><freejoint/><geom type="sphere" size=".1"/></body>'
        xml = takes.model.build_xml()
        xml = xml.replace("</worldbody>", world + "</worldbody>")
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        for degrees in (65, 100, -90):
            a = math.radians(degrees) / 2
            d.qpos[3:7] = [math.cos(a), math.sin(a), 0., 0.]
            h = takes.side_release(m, d, 0.)
            lowest = []
            for name in ("wheelL", "capL", "wheelR", "capR"):
                g = m.geom(name).id
                mesh = m.geom_dataid[g]
                start = m.mesh_vertadr[mesh]
                v = m.mesh_vert[start:start + m.mesh_vertnum[mesh]]
                lowest.append(d.geom_xpos[g, 2] + (v @ d.geom_xmat[g].reshape(3, 3)[2]).min())
            self.assertAlmostEqual(h, d.qpos[2])
            self.assertLess(abs(min(lowest)), 2e-7)
            self.assertEqual(d.time, 0.)
            np.testing.assert_array_equal(d.qvel, 0.)


class RefinedLoadTest(unittest.TestCase):
    def test_contact_onsets_and_impulses(self):
        r = takes.Recorder.__new__(takes.Recorder)
        r.out = {"onsets": {}}
        r._active_contacts = {}
        for j in range(41):
            dt = .001 if j < 39 else .002
            r._onsets(j * .001, dt, {"tyre": 500. if j == 40 else 100.})
        r._onsets(.051, .001, {})
        r._onsets(.052, .00025, {"tyre": 400.})
        a, b = r.out["onsets"]["tyre"]
        self.assertEqual(a[:3], [0., .04, 100.])
        self.assertAlmostEqual(a[3], 4.)
        self.assertEqual(b, [.052, .052, 400., .1])

    def test_only_accepted_substeps_count(self):
        # Force two retries of the same interval. Inject known forces in the observer
        # only. The first retry is discarded, the second has six accepted substeps.
        g = dict(name="testball", solid=True, kind="ball", type="sphere", size=[.1],
                 pos=[.5, 0., .5], mass=.5, dyn=True, body="ball0",
                 body_pos=[.5, 0., .5], body_quat=[1., 0., 0., 0.])
        r = takes.C.robot([g])
        W = takes.Loads(r)
        for t in (np.float64(0.), np.float64(.002)):
            W.body_s = t
            self.assertEqual("body" in W.result()["beyond"], t > 0)
        R = takes.Recorder(r, [g])
        depths = iter([1.5 * takes.C.SINK, 1.5 * takes.C.SINK, 0.])
        r._depth = lambda: next(depths)
        dt = r.m.opt.timestep
        pulses = iter([9000.] * 3 + [3000.] + [0.] * 5)

        def sample():
            values = R._sample_contacts()
            values[2][0] = next(pulses)
            return values

        r.sample_contacts = sample
        r.step()
        R.tick()
        self.assertEqual(r.m.opt.timestep, dt)
        self.assertEqual(R.out["forces"]["samples"], 6)
        self.assertAlmostEqual(R._forces.elapsed, dt)
        stamp, filtered, raw = R.out["press"]["wheelL"]
        self.assertEqual(raw, 3000.)
        self.assertAlmostEqual(stamp, dt / 6, places=6)
        self.assertAlmostEqual(filtered, raw * (1 - math.exp(-2 * math.pi * 100 * dt / 6)))
        r._depth = lambda: 0.
        r.step()
        R.tick()
        self.assertEqual(R.out["forces"]["samples"], 7)
        r.step(2)
        R.tick()
        self.assertNotIn("forces", R.out)


if __name__ == "__main__":
    unittest.main()
