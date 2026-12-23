"""
Standing and walking poses of the film's artificial people (demo/film/people.py: Rocketbox avatars, MIT) and the CC0 things that the scene lacks,
as data for the test pictures: bone turns for scenes.py, meshes for the true outlines in truth.py.

    <bpy python> poses.py <out.npz> <folder with vintage_suitcase, football, dirty_football as glTF>
"""
import os
import sys

import bpy
import numpy as np
from mathutils import Quaternion

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "demo", "film"))
import people as PP  # noqa: E402

THINGS = dict(suitcase="vintage_suitcase", ball_b="football", ball_c="dirty_football")


def load_thing(name, folder):
    """One joined mesh object, middle of its footprint at the origin, standing on z = 0, its long side along x."""
    n = THINGS[name]
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(folder, n, n + ".gltf"))
    new = [o for o in bpy.data.objects if o not in before]
    ms = [o for o in new if o.type == "MESH"]
    if name == "suitcase":                                  # two cases in the file: the closed one that is as wide as a case
        ms = sorted(ms, key=lambda o: o.name)[:1]
    bpy.ops.object.select_all(action="DESELECT")
    for o in ms:
        o.select_set(True)
    bpy.context.view_layer.objects.active = ms[0]
    bpy.ops.object.parent_clear(type="CLEAR_KEEP_TRANSFORM")
    if len(ms) > 1:
        bpy.ops.object.join()
    o = bpy.context.view_layer.objects.active
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    v = np.empty(3 * len(o.data.vertices), np.float32)
    o.data.vertices.foreach_get("co", v)
    v = v.reshape(-1, 3)
    lo, hi = v.min(0), v.max(0)
    if name.startswith("ball") and np.ptp(v[:, 0]) > 0.3:   # two balls side by side: keep the first
        keep = v[:, 0] < lo[0] + 0.24
        import bmesh
        b = bmesh.new()
        b.from_mesh(o.data)
        b.verts.ensure_lookup_table()
        bmesh.ops.delete(b, geom=[b.verts[i] for i in np.flatnonzero(~keep)], context="VERTS")
        b.to_mesh(o.data)
        b.free()
        lo, hi = v[keep].min(0), v[keep].max(0)
    o.data.transform(__import__("mathutils").Matrix.Translation((-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2])))
    for q in [q for q in bpy.data.objects if q not in before and q != o]:
        bpy.data.objects.remove(q)
    o.name = "x_" + name
    return o


def tris(o, dg):
    e = o.evaluated_get(dg)
    m = e.to_mesh()
    m.calc_loop_triangles()
    v, f = np.empty(3 * len(m.vertices), np.float32), np.empty(3 * len(m.loop_triangles), np.int32)
    m.vertices.foreach_get("co", v)
    m.loop_triangles.foreach_get("vertices", f)
    M = np.array(e.matrix_world)
    v = v.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
    e.to_mesh_clear()
    return v.astype(np.float32), f.reshape(-1, 3)


def set_pose(arm, base, loc, yaw, bones, at=(0, 0, 0), turn=0.0):
    """Pose of the library, turned by `turn` about its origin and put down at `at`."""
    c, s = np.cos(turn), np.sin(turn)
    arm.location = (at[0] + c * loc[0] - s * loc[1], at[1] + s * loc[0] + c * loc[1], at[2] + loc[2])
    arm.rotation_mode = "QUATERNION"
    arm.rotation_quaternion = Quaternion((0, 0, 1), yaw + turn) @ base
    for b, q in bones:
        pb = arm.pose.bones[b]
        pb.rotation_mode = "QUATERNION"
        pb.rotation_quaternion = q


def main(out, folder):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    names = ["P_" + c[0] for c in PP.CAST]
    with bpy.data.libraries.load(PP.LIB) as (a, b):
        b.collections = list(names)
    data, R = np.load(PP.GAITS), {}
    for i, n in enumerate(names):
        col = bpy.data.collections[n]
        bpy.context.scene.collection.children.link(col)
        bpy.context.view_layer.update()
        arm = next(o for o in col.objects if o.type == "ARMATURE")
        ms = [o for o in col.objects if o.type == "MESH"]
        w = PP.Walker(arm, PP.CAST[i], data, None, seed=i)
        hz, k = 30, np.arange(120)
        solved = [w.solve(np.c_[1.15 * k / hz, 0 * k, 0 * k, 0 * k, 0 * k + 1.15], hz), w.solve(np.zeros((120, 5)), hz)]      # walking along +x, standing
        base, S = arm.matrix_world.to_quaternion(), arm.matrix_world.to_scale()
        arm.parent, arm.scale = None, S
        period = max(4, int(round(w.stride / 1.15 * hz)))
        picks = [(0, 40 + int(round(period * u / 4))) for u in range(4)] + [(1, 20), (1, 95)]
        for j, (q, t) in enumerate(picks):
            A = solved[q]
            loc = A["loc"][t] - [1.15 * t / hz if q == 0 else 0, 0, 0]
            B = [(b, (v if v.ndim == 1 else v[t])) for b, v in A["bones"].items()]
            set_pose(arm, base, loc, A["yaw"][t], B)
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            V, F_, s = [], [], 0
            for o in ms:
                v, f = tris(o, dg)
                V.append(v), F_.append(f + s)
                s += len(v)
            V, F_ = np.concatenate(V), np.concatenate(F_)
            key = f"{n}|{j}"
            R[key + "|v"], R[key + "|loc"], R[key + "|yaw"] = V, loc, A["yaw"][t]
            R[key + "|q"] = np.array([b[1] for b in B], np.float32)
            if j == 0:
                R[n + "|f"], R[n + "|bones"], R[n + "|base"] = F_, np.array([b[0] for b in B]), np.array(base)
            print(key, "walk" if q == 0 else "stand", V.shape, V.min(0).round(2), V.max(0).round(2), flush=True)
    for n in THINGS:
        o = load_thing(n, folder)
        bpy.context.view_layer.update()
        v, f = tris(o, bpy.context.evaluated_depsgraph_get())
        R["x_" + n + "|v"], R["x_" + n + "|f"] = v, f
        print(n, v.shape, v.min(0).round(3), v.max(0).round(3), flush=True)
    np.savez_compressed(out, **R)


if __name__ == "__main__":
    main(*sys.argv[1:])
