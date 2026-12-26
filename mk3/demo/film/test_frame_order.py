"""Frame state must survive skips, worker splits and restarts. No rendering."""
import importlib.util
import unittest
from unittest.mock import patch

import numpy as np

if importlib.util.find_spec("bpy"):
    import blender_film as bf
    import bpy
    import wind


@unittest.skipUnless(importlib.util.find_spec("bpy"), "Blender Python required")
class FrameOrderTests(unittest.TestCase):
    def test_jump_past_whole_flight(self):
        leaf = bpy.data.objects.new("order test leaf", None)
        bpy.context.scene.collection.objects.link(leaf)
        self.addCleanup(bpy.data.objects.remove, leaf, do_unlink=True)
        leaf.rotation_mode = "QUATERNION"
        leaf["fly"] = [1., 24.]
        leaf["key"] = "test"
        leaf["fly_p"] = np.array([[0, 0, 2], [1, 0, 1], [2, 0, 0]], np.float32).tobytes()
        leaf["fly_q"] = np.array([[32767, 0, 0, 0]] * 3, np.int16).tobytes()
        self.enterContext(patch.object(wind, "_R", {}))
        self.enterContext(patch.object(wind, "left_out", return_value=()))
        breeze = bf.Breeze.__new__(bf.Breeze)
        breeze.__dict__.update(w=wind, fps=24, t0=0., at=None, flying=[leaf], flew={},
                               still=[], plants=[], moving=[], cloth=[])
        for k in (0, 30, 24, 27, 25, 30, 0, 25, 27, 28, 24):
            with self.subTest(k=k):
                self.assertEqual(breeze(k), [leaf] if k == 25 else [])
                if k != 25:
                    self.assertEqual(tuple(leaf.location), (0., 0., 2.) if k <= 24 else (2., 0., 0.))
                    self.assertIsNone(leaf.animation_data)

    def test_empty_short_and_restored_overlays(self):
        path = [[0., 0.], [1., 0.], [2., 0.]]
        goal = [2., 0.]
        r = dict(hz=24, B=dict(base=np.array([[0., 0., 0., 1., 0., 0., 0.]])),
                 path=[[0, path], [1, []], [2, path], [3, [[0., 0.], [.05, 0.], [.1, 0.]]]],
                 goal=[[0, goal], [1, None], [2, goal], [3, None]])
        ov = bf.Overlays.__new__(bf.Overlays)
        ov.__dict__.update(F=dict(fps=24), s={"from": 0., "speed": 1., "overlays": ["path", "goal"]},
                           r=r, key={}, ob={}, col=bpy.context.scene.collection, mat={"path": None, "goal": None},
                           ground=lambda x, y: np.zeros(np.shape(x)))
        self.addCleanup(lambda: [ov._set(name, None, None) for name in list(ov.ob)])
        for k in (0, 1, 2, 3, 0, 3, 1, 2):
            with self.subTest(k=k):
                ov.update(k)
                self.assertEqual(set(ov.ob), {"path", "goal"} if k in (0, 2) else set())
