"""Static sight lines in the packed campus, with Blender 5 Python. No rendering, animation edits or saves."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np


def fingerprint(path, algorithm):
    with path.open("rb") as f:
        return hashlib.file_digest(f, algorithm).hexdigest()


def corridor(graph, eyes, targets):
    """Build the static scene BVH once. Keep meshes whose boxes meet the whole ray volume."""
    from mathutils.bvhtree import BVHTree

    envelope = np.concatenate((eyes, targets.reshape(-1, 3)))
    lo, hi = envelope.min(axis=0) - 0.05, envelope.max(axis=0) + 0.05
    lo[2] = min(lo[2], -0.3)  # include the positive controls
    vertices, faces, objects, ends = [], [], [], []
    nvert = ntri = checked = 0
    for instance in graph.object_instances:
        obj = instance.object
        if obj.hide_render or obj.type in (
            "CAMERA",
            "LIGHT",
            "EMPTY",
            "ARMATURE",
            "LATTICE",
        ):
            continue
        checked += 1
        M = np.asarray(instance.matrix_world)
        R, t = M[:3, :3], M[:3, 3]
        corners = np.asarray(obj.bound_box)
        if not (corners == -1).all():
            bound = corners @ R.T + t
            if (bound.min(axis=0) > hi).any() or (bound.max(axis=0) < lo).any():
                continue
        if obj.type not in ("MESH", "CURVE", "FONT", "SURFACE", "META"):
            raise ValueError(f"unexamined object {obj.name} of type {obj.type}")
        mesh = obj.data if obj.type == "MESH" else obj.to_mesh()
        try:
            mesh.calc_loop_triangles()
            if not mesh.loop_triangles:
                continue
            x = np.empty((len(mesh.vertices), 3), dtype=np.float32)
            f = np.empty((len(mesh.loop_triangles), 3), dtype=np.int32)
            mesh.vertices.foreach_get("co", x.ravel())
            mesh.loop_triangles.foreach_get("vertices", f.ravel())
            vertices.append(x @ R.T + t)
            faces.append(f + nvert)
            nvert += len(x)
            ntri += len(f)
            ends.append(ntri)
            objects.append(obj.name)
        finally:
            if obj.type != "MESH":
                obj.to_mesh_clear()
    if not ntri:
        raise ValueError("empty campus corridor")
    stats = {
        "evaluated_instances": checked,
        "corridor_instances": len(objects),
        "triangles": ntri,
    }
    print(stats, flush=True)
    bvh = BVHTree.FromPolygons(
        np.concatenate(vertices), np.concatenate(faces), all_triangles=True
    )
    ends = np.array(ends)

    def cast(start, direction, length):
        point, _, index, _ = bvh.ray_cast(start, direction, length)
        return point, None if index is None else objects[
            np.searchsorted(ends, index, side="right")
        ]

    return cast, stats


def check(world, path, output):
    import bpy
    from mathutils import Vector

    with np.load(path, allow_pickle=False) as data:
        eyes, targets, names = data["eyes"], data["targets"], data["names"]
        campus = str(data["campus"])
        recording = str(data["recording"])
        plan = str(data["plan"])
        times = data["frames"]
        half = float(data["shutter_half"])
    if (
        eyes.shape != (384 * 5, 3)
        or targets.shape != (len(eyes), len(names), 3)
        or len(names) < 17
        or not 0 < half < 0.25
    ):
        raise ValueError("incomplete ray data")
    if not (
        np.isfinite(eyes).all()
        and np.isfinite(targets).all()
        and (targets[..., 2] > 0).all()
    ):
        raise ValueError("invalid ray")
    if not np.allclose(
        times,
        (np.arange(384)[:, None] + [-0.25, -half, 0.0, half, 0.25]).ravel(),
        rtol=0,
        atol=1e-10,
    ):
        raise ValueError("incomplete shutter coverage")
    if fingerprint(world, "sha1") != campus:
        raise ValueError("different campus")
    if bpy.app.version[0] != 5:
        raise ValueError("use Blender 5")
    bpy.ops.wm.open_mainfile(
        filepath=str(world.resolve()), load_ui=False, use_scripts=False
    )
    scene = bpy.context.scene
    # Match the visibility of the static render scene, including transparent objects conservatively.
    # Select the same collection as blender_film.choose_scene("campus").
    for group in ("campus", "studio"):
        collection = bpy.data.collections.get(group)
        if collection:
            collection.hide_render = group != "campus"
            for layer in scene.view_layers[0].layer_collection.children:
                if layer.name == group:
                    layer.exclude = group != "campus"
    scene.frame_set(0)
    for obj in scene.objects:
        obj.hide_viewport = obj.hide_render
    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    cast, stats = corridor(graph, eyes, targets)
    controls = []
    for i in (0, len(eyes) // 2, len(eyes) - 1):
        above = Vector(eyes[i])
        ok, point, _, _, obj, _ = scene.ray_cast(
            graph, above, Vector((0, 0, -1)), distance=above.z + 0.25
        )
        if not ok or abs(point.z) > 0.08:
            raise ValueError(f"road under the camera missing at {times[i]}")
        road, name = cast(above, Vector((0, 0, -1)), above.z + 0.25)
        if name != obj.name or (road - point).length > 1e-4:
            raise ValueError(f"BVH disagrees with Blender on the road at {times[i]}")
        controls.append([float(times[i]), obj.name, float(point.z)])
    print("road controls", controls, flush=True)
    hits = []
    worst = {}
    for i, eye in enumerate(eyes):
        start = Vector(eye)
        for label, target in zip(names, targets[i]):
            direction = Vector(target) - start
            length = direction.length
            if length <= 0.01:
                raise ValueError("camera too near target")
            unit = direction.normalized()
            point, name = cast(start, unit, length)
            if i in (0, len(eyes) // 2, len(eyes) - 1):
                ok, ref, _, _, _, _ = scene.ray_cast(
                    graph, start, unit, distance=length
                )
                if ok != (point is not None) or (ok and (point - ref).length > 1e-4):
                    raise ValueError(
                        f"BVH disagrees with Blender at {times[i]} on {label}"
                    )
            if point is not None:
                hits.append(
                    [
                        float(times[i]),
                        str(label),
                        name,
                        float((point - start).length),
                    ]
                )
                worst[name] = worst.get(name, 0) + 1
        if i % 192 == 0:
            print(i, "samples checked", len(hits), "occlusions", flush=True)
    result = {
        "campus_sha1": campus,
        "recording_sha256": recording,
        "plan_sha256": plan,
        "rays_sha256": fingerprint(path, "sha256"),
        "bpy": bpy.app.version_string,
        "samples": len(eyes),
        "count": len(eyes) * len(names),
        "blocked": len(hits),
        "occluders": worst,
        "first_hits": hits[:30],
        "targets": names.tolist(),
        "road_controls": controls,
        "bvh": stats,
        "direct_sight_checks": 3 * len(names),
    }
    output.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n")
    print(result, flush=True)
    if hits:
        raise ValueError("campus blocks the proposed shot")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("world", "rays", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args(
        sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else None
    )
    check(args.world, args.rays, args.output)
