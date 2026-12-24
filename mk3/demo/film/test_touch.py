"""Surface and containment regressions. Run in Blender Python, with no rendering.

The optional recorded-pose comparison uses the unmodified baseline named in
TOUCH_BASELINE. TOUCH_TAKE points to a recorded JSON file. TOUCH_CASE selects
stairs, kerb or home. See handoff/touch.md for the fixture description.
"""

import gc
import hashlib
import importlib.util
import json
import os
import sys
import time
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
if importlib.util.find_spec("bpy") is not None:
    import blender_film as bf
    import bpy
    import filmspec as fs
    import pierce
    import touch
    import verify
else:
    bpy = None


def part(code, tri, kind):
    v, i = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    return code.Mesh(kind, kind, v, i.reshape(-1, 3).astype(np.int32), kind)


@unittest.skipUnless(bpy, "Blender Python required")
class Surface(unittest.TestCase):
    def test_containment_and_expiry(self):
        box = pierce.box
        m = part(touch, box((-0.0025,) * 3, (0.0025,) * 3), "robot")
        e = part(touch, box((-0.05,) * 3, (0.05,) * 3), "world")
        self.assertTrue(touch.separate(m, e))
        self.assertGreater(touch.depth(m, e)[0], 0.04)
        self.assertIsNone(m._t)
        self.assertIsNotNone(e._t)
        touch.forget([e], after=0)
        self.assertFalse(hasattr(e, "_boxes"))
        self.assertIsNone(e._t)
        self.assertEqual(touch.depth(m, e), touch.depth(e, m))

    def test_boundary(self):
        # For world first, depth always runs the original overlap operation.
        box = pierce.box
        for offset in (0.0, 8.5, 127.75):
            e = part(touch, box((-1, -1, -0.2), (1, 1, 0)) + offset, "world")
            for z in (
                -0.003,
                -0.00010001,
                -0.0000999,
                -1e-7,
                -1e-12,
                0.0,
                1e-12,
                1e-7,
                0.0000999,
                0.00010001,
                0.003,
            ):
                with self.subTest(offset=offset, z=z):
                    m = part(
                        touch, box((0, 0, z), (0.05, 0.05, 0.05)) + offset, "robot"
                    )
                    if touch.separate(m, e):
                        self.assertEqual(m.tree.overlap(e.tree), [])
                    if z <= 0:
                        self.assertFalse(touch.separate(m, e))
                    self.assertFalse(touch.separate(e, m))

    def test_penetrating_ground(self):
        floor = part(touch, pierce.box((-1, -1, -0.2), (1, 1, 0)), "world")
        cube = part(touch, pierce.box((0, 0, -0.003), (0.05, 0.05, 0.05)), "robot")
        # Same geometry without the static broad phase.
        other = touch.Mesh("floor", "floor", floor.v, floor.tri, "clutter")
        self.assertFalse(touch.separate(cube, floor))
        result = touch.depth(cube, floor)
        self.assertAlmostEqual(result[0], 0.003, places=6)
        self.assertEqual(result, touch.depth(cube, other))

    def test_random(self):
        rng = np.random.default_rng(625)
        e = part(touch, pierce.window(0.002, 0.04, 0.012), "world")
        count = 0
        for _ in range(160):
            pts = rng.uniform(-0.003, 0.003, (5, 3, 3)) + rng.uniform(-0.02, 0.02, 3)
            m = part(touch, pts, "robot")
            if touch.separate(m, e):
                count += 1
                self.assertEqual(m.tree.overlap(e.tree), [])
        self.assertGreater(count, 20)

    def test_gc(self):
        active = gc.isenabled()
        try:
            for mode in (False, True):
                (gc.enable if mode else gc.disable)()
                m = part(touch, pierce.box((0, 0, 0), (0.01, 0.01, 0.01)), "robot")
                self.assertIsNotNone(m.tree)
                self.assertEqual(gc.isenabled(), mode)
        finally:
            (gc.enable if active else gc.disable)()

    def test_answers(self):
        self.assertEqual(touch.test(), 0)

    @unittest.skipUnless(
        bpy and Path(touch.PAD).is_file(),
        "Generate pad_on_edge.json before the rubber checks",
    )
    def test_rubber_and_rays(self):
        self.assertEqual(verify.test(), 0)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def fixture(case):
    """Use actual recorded transforms, evaluated CAD and the corresponding floor objects."""
    take = Path(os.environ["TOUCH_TAKE"]).resolve()
    fs.REC = str(take.parent)
    cs = {
        "stairs": (
            19.0,
            240,
            37,
            ["stairs", "square_slabs", "pavement_slabs"],
            "stairs",
        ),
        "kerb": (
            4.0,
            96,
            27,
            [
                "street",
                "gutter",
                "zebra_stripes",
                "zebra_kerbs",
                "pavement_slabs",
                "pavement_bed",
                "kerb",
                "kerb_joints",
            ],
            "zebra_kerbs",
        ),
        "home": (0.6, 120, 54, ["studio_floor"], "studio_floor"),
    }
    start, n, k, names, required = cs[case]
    studio = case == "home"
    world = os.environ["WORKSHOP" if studio else "CAMPUS"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(world, link=False) as (src, dst):
        dst.objects = [x for x in src.objects if x in names]
    for o in dst.objects:
        bpy.context.scene.collection.objects.link(o)
    bpy.context.view_layer.update()
    s = {
        "id": case,
        "rec": take.stem,
        "scene": "studio" if studio else "campus",
        "n": n,
        "speed": 1.0,
        "from": start,
    }
    F = {"fps": 24, "shots": [s]}
    # Isolate mesh queries from crowd animation and grading.
    act = bf.Actors(F, s, True)
    scene = bpy.context.scene
    scene.frame_set(0)
    env = touch.surroundings(act)
    act.rubber = touch.Rubber(act, env, (lambda x, y: 0 * x) if studio else None)
    act.goto(scene, k)
    dg = bpy.context.evaluated_depsgraph_get()
    parts = []
    for name, o in act.parts.items():
        group = act.meta[name]["body"]
        if o in act.rubber.P:
            m = touch.evaluated(o, dg, group, "tread")
        elif o.data.shape_keys:
            m = touch.evaluated(o, dg, group, "robot")
        else:
            m = touch.rigid(o, dg, group, "robot")
        if m is not None:
            parts.append(m)
    info = {
        "case": case,
        "frame": k,
        "source_s": start + k / 24,
        "parts": len(parts),
        "environment": {m.name: len(m.tri) for m in env},
        "record": sha(take),
        "robot": sha(Path(fs.ROBOT) / "robot.glb"),
        "world": Path(world).name,
        "position": list(act.bodies["base"].evaluated_get(dg).matrix_world.translation),
    }
    print("Scene sample", info, flush=True)
    if required not in info["environment"]:
        raise ValueError(f"{required} missing")
    return parts, env, info


def trial(code, parts, env, world, pairs):
    def cold(x):
        return code.Mesh(x.name, x.group, x.v, x.tri, x.kind)

    m, e = [cold(x) for x in parts], [cold(x) for x in env]
    gc.collect()
    start = time.process_time()
    w = [code.depth(m[i], e[j]) for i, j in world]
    mid = time.process_time()
    n = sum(len(x.tri) for x in m if x._t is not None)
    a = [code.depth(m[i], m[j]) for i, j in pairs]
    end = time.process_time()
    ans = (w, a)
    result = {
        "cpu_s": end - start,
        "world_s": mid - start,
        "self_s": end - mid,
        "world_triangles_bvh": n,
        "all_triangles_bvh": sum(len(x.tri) for x in m if x._t is not None),
        "positive": [sum(d > 0 for d, pt in r) for r in ans],
        "sha256": hashlib.sha256(repr(ans).encode()).hexdigest(),
    }
    print(code.__name__, result, flush=True)
    return result, ans


@unittest.skipUnless(
    bpy and os.getenv("TOUCH_CASE"), "Optional recorded-pose comparison"
)
class Recorded(unittest.TestCase):
    def test_same_meshes(self):
        source = Path(os.environ["TOUCH_BASELINE"])
        self.assertEqual(
            sha(source),
            "84c43548aa8ab53b29ef59ae98aed3ab6a55bdb2cc2b21fa7c30339fb0af083d",
            "Use the pre-optimization baseline from handoff/touch.md",
        )
        spec = importlib.util.spec_from_file_location("baseline", source)
        original = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(original)
        case = os.environ["TOUCH_CASE"]
        parts, env, report = fixture(case)
        world = [
            (i, j)
            for i, m in enumerate(parts)
            for j, e in enumerate(env)
            if (e.lo < m.hi).all() and (m.lo < e.hi).all()
        ]
        pairs = [
            (i, j)
            for i, a in enumerate(parts)
            for j, b in enumerate(parts[:i])
            if a.group != b.group and not ((a.lo > b.hi).any() or (b.lo > a.hi).any())
        ]
        self.assertGreater(len(pairs), 0)
        report.update(
            bpy=bpy.app.version_string,
            numpy=np.__version__,
            baseline=sha(source),
            candidate=sha(touch.__file__),
            world_pairs=len(world),
            self_pairs=len(pairs),
        )
        report["original"], a = trial(original, parts, env, world, pairs)
        report["optimized"], b = trial(touch, parts, env, world, pairs)
        self.assertEqual(a, b)
        self.assertEqual(report["original"]["sha256"], report["optimized"]["sha256"])
        report.update(separate=sum(touch.separate(parts[i], env[j]) for i, j in world))
        print(json.dumps(report, indent=2))
        if path := os.getenv("TOUCH_REPORT"):
            with open(path, "x") as out:
                json.dump(report, out, indent=2)


if __name__ == "__main__":
    unittest.main()
