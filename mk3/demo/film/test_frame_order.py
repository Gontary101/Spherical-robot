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


@unittest.skipUnless(importlib.util.find_spec("bpy"), "Blender Python required")
class CardStatusTests(unittest.TestCase):
    def test_single_sample(self):
        for line, expected in [
            (" 958, Tesla T4\n", (958, "Tesla T4")),
            (" 0 , NVIDIA RTX 6000 Ada Generation  \n", (0, "NVIDIA RTX 6000 Ada Generation")),
            ('4, "Example, with comma"\n', (4, "Example, with comma")),
        ]:
            with self.subTest(line=line), patch.object(bf.subprocess, "run") as run:
                run.return_value.stdout = line
                self.assertEqual(bf.card_status(), expected)
                run.assert_called_once_with(
                    ["nvidia-smi", "--query-gpu=memory.used,name", "--format=csv,noheader,nounits"],
                    capture_output=True, text=True, timeout=10, check=True)

    def test_unavailable_or_ambiguous(self):
        for line in ("", "4", "4,", "0, [N/A]", "-1, T4", "500, T4\n900, L4",
                     "500, T4\n500, T4", "[N/A], Tesla T4", '1,"unclosed', "5, a, b"):
            with self.subTest(line=line), patch.object(bf.subprocess, "run") as run:
                run.return_value.stdout = line
                self.assertEqual(bf.card_status(), (0, ""))

    def test_driver_error(self):
        for exc in (FileNotFoundError(), bf.subprocess.TimeoutExpired("nvidia-smi", 10),
                    bf.subprocess.CalledProcessError(1, "nvidia-smi")):
            with self.subTest(error=type(exc)), patch.object(bf.subprocess, "run", side_effect=exc):
                self.assertEqual(bf.card_status(), (0, ""))

    def test_native_cycles_profile(self):
        from tools import frame_batches as batch

        # No GPU is needed to inspect RNA settings or the single-precision
        # value Blender stores for the requested adaptive threshold.
        scene = bpy.data.scenes.new("profile_inspection")
        self.addCleanup(bpy.data.scenes.remove, scene)
        window = bpy.context.window
        self.addCleanup(setattr, window, "scene", window.scene)
        window.scene = scene
        with patch.object(bf, "gpu", return_value="CPU"), patch.object(bf, "DIET", True):
            bf.setup(bf.Q["final"], 2)
            settings = bf.profile(scene, "final")
        expected = batch.expected_profile(None)
        expected.update(device="CPU", diet=True, gpu_denoise=False)
        self.assertEqual(settings, expected)
