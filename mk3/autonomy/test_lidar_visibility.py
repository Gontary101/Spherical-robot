"""When the mast retracts the camera still measures terrain. Prior gaps stay unknown."""
import unittest
import numpy as np
from planner import Terrain
from perception import ElevationMap

class TestVisibility(unittest.TestCase):
    def setUp(self):
        self.xy = np.zeros(2)
        self.m = m = ElevationMap(self.xy)
        m.t_az[:] = 0.
        m.eye[2] = .673
        self.t = Terrain(m)

    def advance(self, up, count):
        self.m.lidar_exposed = up
        for _ in range(count):
            self.m.t += .1
            self.t.update(self.xy,56)

    def test_retraction(self):
        self.advance(False, 6)
        self.assertFalse(self.t.known.any())
        self.assertFalse(self.t.look.any())
        self.assertFalse(self.t.drop.any())
        self.advance(True, 5)
        self.assertTrue(self.t.look.max() >= 5)
        self.assertTrue(self.t.drop.any())
        recorded = self.t.drop.copy()
        self.advance(False, 2)
        self.assertTrue(self.t.drop[recorded].all())

    def test_measured_hole(self):
        a,b = self.m.idx(.95,0.)
        self.m.t_hole[a-3:a+3,b-3:b+3] = 0.
        self.advance(False, 1)
        self.assertTrue(self.t.drop[a,b])
        self.assertFalse(self.t.known[a,b])

    def test_camera_obstacle(self):
        self.m.h[:] = 0.
        a,b = self.m.idx(1.,0.)
        self.m.h[a-1:a+2,b-1:b+2] = .45
        self.m.t_seen[:] = 0.
        self.advance(False, 1)
        self.assertTrue(self.t.tall[a,b])

if __name__ == '__main__':
    unittest.main()
