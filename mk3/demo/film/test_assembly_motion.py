"""Replayed part transforms and shutter keys must not depend on frame order. No rendering."""
import importlib.util
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

if importlib.util.find_spec("bpy"):
    import bpy
    import robot_shots as rs


SHOT = {"n": 5, "show": {"build": {"k": [[0., 1.], [1., 5.]], "ease": False}}}


def oscillation(plan, piece, r):
    # Frames 1 and 3 have equal central poses but travel opposite ways.
    p = np.zeros((len(r), 3))
    p[:, 0] = (r - 2.) * (r - 4.) * .02
    return p, np.tile([1., 0., 0., 0.], (len(r), 1)), np.zeros_like(r)


@unittest.skipUnless(importlib.util.find_spec("bpy"), "requires Blender")
class AssemblyMotionTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.object(rs.RB, "pose", side_effect=oscillation))

    def test_motion_curves_after_jumps(self):
        scene = bpy.context.scene
        self.addCleanup(scene.frame_set, scene.frame_current, subframe=scene.frame_subframe)

        def sample(small, frames):
            obj = bpy.data.objects.new("assembly_probe", None)
            scene.collection.objects.link(obj)
            obj.rotation_mode = "QUATERNION"
            a = SimpleNamespace(plan={}, s=SHOT, drop_=0., small={"part": small},
                                rest={}, pieces={"part": ["part"]}, line={}, stood={}, parts={"part": obj})
            a.motion = rs.AssemblyMotion(SHOT, a.plan, a.small, a.drop_)
            try:
                for k in frames:
                    rs.Actors.build(a, k)
                    scene.frame_set(k)
                poses = []
                for t in (k - .25, k, k + .25):
                    scene.frame_set(int(t), subframe=t - int(t))
                    poses.append(np.array(obj.matrix_world))
                return np.array(poses)
            finally:
                action = obj.animation_data and obj.animation_data.action
                bpy.data.objects.remove(obj, do_unlink=True)
                if action:
                    bpy.data.actions.remove(action)

        for small in (False, True):
            for start, end in ((1, 3), (3, 1)):
                with self.subTest(small=small, start=start):
                    fresh = sample(small, [end])
                    self.assertFalse(np.array_equal(fresh[0], fresh[-1]))
                    np.testing.assert_array_equal(sample(small, [start, end]), fresh)

    def test_cached_pose_matches_fresh_including_fractional_time(self):
        part_sizes = {"nut": True, "cap": False}
        motion = rs.AssemblyMotion(SHOT, {}, part_sizes, .007)
        direct = rs.AssemblyMotion(SHOT, {}, part_sizes, .007)
        direct.cache.clear()
        for k in (0, 4, 2, 1, 3, 3, 2.25, 1, -1, 5):
            for a, b in zip(motion.frame(k), direct.frame(k), strict=True):
                self.assertEqual(a[0], b[0])
                for value, reference in zip(a[1:], b[1:], strict=True):
                    np.testing.assert_array_equal(value, reference)
                # The caller aligns quaternion signs within this shutter.
                a[3][1] *= -1

    def test_production_memory_limit(self):
        large = {**SHOT, "n": 1000000}
        motion = rs.AssemblyMotion(large, {}, {"nut": True}, 0.)
        self.assertFalse(motion.cache)
        item, = motion.frame(42)
        self.assertEqual(item[2].shape, (3, 3))
