"""python check_selfcut.py [--studio] x.blend: printed and thin sheets that cut, or nearly touch, another part of the SAME object (check_overlap only compares objects).
Exceptions are named in RIGHT with what they are; their measure is printed and must stay under the limit given there."""
import os
import re
import sys

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bl  # noqa: E402

NEAR = 0.00012                                                # m: closer than this two sheets flicker in the picture
RIGHT = {("lobby_fittings", "pins"): ("shafts of pins go through the notices of the board", ("brass", "enamel_white", "sign_red"), 0.0110),
         ("board0", "chalk"): ("film of chalk on the slate, distance to it", (), 0.00006)}


def tree(v, t):
    return BVHTree.FromPolygons(v.tolist(), t.tolist(), all_triangles=True)


def check(o):
    mats = [m.name if m else "" for m in o.data.materials]
    P = [i for i, m in enumerate(mats) if re.match(r"print|tape|chalk|note|newsprint", m)]
    if not P:
        return 0, []
    o.data.calc_loop_triangles()
    T = o.data.loop_triangles
    t, mi = np.empty(len(T) * 3, np.int32), np.empty(len(T), np.int32)
    T.foreach_get("vertices", t)
    T.foreach_get("material_index", mi)
    t, v = t.reshape(-1, 3), bl.arrays(o.data)[0].astype(float)
    bad, known = 0, []
    pins = np.isin(mi, [i for i, m in enumerate(mats) if m in RIGHT.get((o.name, "pins"), ("", ()))[1]])
    for i in P:
        a, b, near = t[mi == i], t[(mi != i) & ~pins], NEAR
        if not len(a) or not len(b):
            continue
        A, B = tree(v, a), tree(v, b)
        n, c = A.overlap(B), v[a].mean(1)
        d = min(B.find_nearest(q)[3] for q in c.tolist())
        if (o.name, mats[i]) in RIGHT:
            near = RIGHT[o.name, mats[i]][2]
            known.append((o.name, mats[i], RIGHT[o.name, mats[i]][0], d))
        if pins.any() and A.overlap(tree(v, t[pins])):
            text, _, limit = RIGHT[o.name, "pins"]
            j = np.unique([q[1] for q in A.overlap(tree(v, t[pins]))])
            deep = float(max(np.ptp(v[t[pins][k]] @ np.array([1.0, 0, 0])) for k in j))       # how far such a shaft reaches, across the board
            known.append((o.name, mats[i], text, deep))
            if deep > limit:
                bad += 1
                print(f"{o.name:22s} {mats[i]:12s} pin {1e3 * deep:.1f} mm long, more than {1e3 * limit:.1f}")
        f = np.cross(v[a[:, 1]] - v[a[:, 0]], v[a[:, 2]] - v[a[:, 0]])
        f /= np.linalg.norm(f, axis=1)[:, None] + 1e-12
        own = [set(map(tuple, np.round(v[q], 5).tolist())) for q in a]                          # neighbours of the same kind lying in one plane
        s = [(x, y) for x, y in A.overlap(A) if x < y and not own[x] & own[y] and abs(f[x] @ f[y]) > 0.999]
        if n or d < near:
            bad += 1
            print(f"{o.name:22s} {mats[i]:12s} cuts {len(n)} pairs, nearest {1e3 * d:.2f} mm", f"at {np.round(c[n[0][0]], 3)}" if n else "")
        if s:
            bad += 1
            print(f"{o.name:22s} {mats[i]:12s} {len(s)} pairs of its own cross", np.round(c[s[0][0]], 3))
    return bad, known


def main():
    bpy.ops.wm.open_mainfile(filepath=sys.argv[-1], use_scripts=False, load_ui=False)
    seen, bad, known = set(), 0, []
    collection = "studio" if "--studio" in sys.argv[1:-1] else "campus"
    for o in bpy.data.collections[collection].all_objects:
        if o.type == "MESH" and o.data.name not in seen:
            seen.add(o.data.name)
            b, k = check(o)
            bad, known = bad + b, known + k
    if not seen:
        raise RuntimeError(f"no meshes in {collection}")
    for n, m, text, d in known:
        print(f"right as it is: {n} {m}: {text}, {1e3 * d:.2f} mm")
    print("RESULT", "FAIL" if bad else "PASS", f"selfcut: {len(seen)} meshes, {bad} faults, {len(known)} named exceptions")
    return bad


if __name__ == "__main__":
    n = main()
    sys.stdout.flush()
    os._exit(1 if n else 0)
