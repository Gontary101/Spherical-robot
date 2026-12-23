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


if __name__ == "__main__":
    unittest.main()
