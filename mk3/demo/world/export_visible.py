"""Visible meshes of out/campus.blend as plain arrays for the overlap and contact checks: out/visible.npz

    name|v  float32 (n, 3)  world space, movable things in their starting pose      name|f  int32 (m, 3)
    names   all objects     dyn  names of the movable ones     pose  their (x y z qw qx qy qz): local = R(q)^T (v - x)
    soft    foliage, litter: leaves and plants that give way

    <bpy python> export_visible.py
"""
import os
import sys

import bpy
import mathutils
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bl  # noqa: E402
import layout as L  # noqa: E402

SKIP = ("park_tree", "house_park", "house_ne_end", "house_se_end")
SOFT = ("plant", "weed", "fallen_leaves", "cigarette_ends", "fly_")


def weld(v, f):
    """Vertices are split at edges for shading: join them again."""
    _, i, j = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_index=True, return_inverse=True)
    f = j.reshape(-1)[f]
    return v[i], f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]


def main(blend=os.path.join(bl.HERE, "out", "campus.blend"), out=os.path.join(bl.HERE, "out", "visible.npz")):
    bpy.ops.wm.open_mainfile(filepath=blend, use_scripts=False)
    D, names, soft = {}, [], []
    dyn = [t[0] for t in L.THINGS if t[6]] + ["door_leaf"]
    pose = []
    for o in bpy.data.collections["campus"].all_objects:
        if o.type != "MESH" or o.name.startswith(SKIP):
            continue
        parts = {o.name: None}
        me = o.data
        v, t = bl.arrays(me)
        if o.name.startswith("tree"):                        # wood and leaves apart
            mi = np.empty(len(me.loop_triangles), np.int32)
            me.loop_triangles.foreach_get("material_index", mi)
            wood = [i for i, m in enumerate(me.materials) if m.name.startswith("bark")]
            w = np.isin(mi, wood)
            parts = {o.name: w, o.name + "_leaves": ~w}
        q = o.rotation_quaternion if o.rotation_mode == "QUATERNION" else o.rotation_euler
        M = np.array(mathutils.Matrix.LocRotScale(o.location, q, o.scale))
        w = (v.astype(float) @ M[:3, :3].T + M[:3, 3])
        for n, keep in parts.items():
            f = t if keep is None else t[keep]
            if not len(f):                                   # leaves that are instances of small sprays: they give way, not checked
                continue
            u, i = np.unique(f, return_inverse=True)
            a, b = weld(w[u], i.reshape(-1, 3))
            D[n + "|v"], D[n + "|f"] = a.astype(np.float32), b.astype(np.int32)
            names.append(n)
            if (n.startswith(SOFT) and not n.startswith("planter")) or n.endswith("_leaves"):
                soft.append(n)
        if o.name in dyn:
            q = o.rotation_quaternion
            pose.append([*o.location, q.w, q.x, q.y, q.z])
    dyn = [n for n in names if n in dyn]
    np.savez_compressed(out + ".tmp.npz", names=np.array(names), dyn=np.array(dyn), pose=np.array(pose), soft=np.array(soft), state=np.array(bpy.context.scene.get("state", "{}")), **D)
    os.replace(out + ".tmp.npz", out)
    print("wrote", out, len(names), "objects", sum(len(D[n + "|f"]) for n in names), "triangles")


if __name__ == "__main__":
    main(*sys.argv[1:])
