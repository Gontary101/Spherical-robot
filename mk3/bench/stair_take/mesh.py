"""Probe the packed, unmodified granite staircase against the measured loaded contact locations."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def probe(world, out, report):
    import bpy
    from mathutils.bvhtree import BVHTree

    with world.open("rb") as stream:
        campus = hashlib.file_digest(stream, "sha1").hexdigest()
    pin = json.loads(
        (Path(__file__).resolve().parents[2] / "demo/film/scenes.json").read_text()
    )["campus"]
    if campus not in pin["sha1"] or bpy.app.version[0] != 5:
        raise ValueError("use the pinned scene and Blender 5")
    rec = json.loads((out / "stairs.json").read_text())
    raw = out / "raw.npz"
    with raw.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    if digest != rec["info"]["raw_sha256"]:
        raise ValueError("wrong contact history")
    with np.load(raw, allow_pickle=False) as f:
        points = f["contact"]
        names = f["names"]
    bpy.ops.wm.open_mainfile(
        filepath=str(world.resolve()), load_ui=False, use_scripts=False
    )
    group = bpy.data.collections["campus"]
    scene = bpy.context.scene
    if not np.isclose(scene.unit_settings.scale_length, 1.0, atol=1.0e-6, rtol=0.0):
        raise ValueError("scene units differ from metres")
    hits = points[points[:, 13] > 0]
    terrain = names[hits[:, 2].astype(int)]
    pos = hits[:, 4:7] - 0.5 * hits[:, 3, None] * hits[:, 7:10]
    nearest = np.full_like(pos, np.nan)
    counts = {}
    for prefix, name in (
        ("stair", "stairs"),
        ("square", "square_slabs"),
        ("pave", "pavement_slabs"),
    ):
        obj = group.all_objects.get(name)
        if obj is None or obj.hide_render:
            raise ValueError(f"{name} missing")
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        mesh = evaluated.data
        mesh.calc_loop_triangles()
        xyz = np.empty((len(mesh.vertices), 3), np.float32)
        tri = np.empty((len(mesh.loop_triangles), 3), np.int32)
        mesh.vertices.foreach_get("co", xyz.ravel())
        mesh.loop_triangles.foreach_get("vertices", tri.ravel())
        matrix = np.asarray(evaluated.matrix_world)
        world_xyz = xyz @ matrix[:3, :3].T + matrix[:3, 3]
        bvh = BVHTree.FromPolygons(world_xyz, tri, all_triangles=True)
        idx = np.flatnonzero(np.char.startswith(terrain, prefix))
        if not len(idx):
            raise ValueError(f"no loaded contacts on {name}")
        nearest[idx] = np.array([bvh.find_nearest(p)[0] for p in pos[idx]])
        counts[name] = {"triangles": len(tri), "contacts": len(idx)}
        del bvh
    if not np.isfinite(nearest).all():
        raise ValueError("unsupported contact surface")
    distance = 1000 * np.linalg.norm(nearest - pos, axis=1)
    signed = 1000 * np.sum((nearest - pos) * hits[:, 7:10], axis=1)
    result = []
    for label in ["pave", *[f"stair{i}" for i in range(7)], "square"]:
        idx = np.flatnonzero(np.char.startswith(terrain, label))
        if not len(idx):
            raise ValueError("no loaded contact on " + label)
        worst = idx[np.argmax(distance[idx])]
        result.append(
            {
                "surface": label,
                "contacts": len(idx),
                "max_mm": float(distance[worst]),
                "median_mm": float(np.median(distance[idx])),
                "p99_mm": float(np.percentile(distance[idx], 99)),
                "min_signed_mm": float(signed[idx].min()),
                "max_signed_mm": float(signed[idx].max()),
                "worst_contact_m": pos[worst].tolist(),
                "worst_mesh_m": nearest[worst].tolist(),
                "max_t": float(hits[worst, 0] * 0.002),
            }
        )
    data = {
        "campus_sha1": campus,
        "raw_sha256": digest,
        "bpy": bpy.app.version_string,
        "objects": counts,
        "contacts": len(pos),
        "max_mm": float(distance.max()),
        "count_over_5mm": int((distance > 5.0).sum()),
        "steps": result,
    }
    with report.open("x") as f:
        json.dump(data, f, indent=2, allow_nan=False)
    print(json.dumps(data, indent=2))
    if data["count_over_5mm"]:
        raise ValueError("decorated stone departs by more than the 5 mm survey range")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("world", "take", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    probe(args.world, args.take, args.output)
