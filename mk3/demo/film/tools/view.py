"""Before a shot is rendered: what stands in the way and what is in the sun. FILM=... $BPY tools/view.py <campus.blend> <shot,shot|all> [frames, 3]
Per frame: share of the robot and of every person that the camera sees and that the sun reaches, where they are in the picture, and what blocks."""
import collections, os, sys
import bpy, numpy as np
from mathutils import Vector
H = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path[:0] = [H, os.path.join(H, ".."), os.path.join(H, "..", "world")]
import filmspec as FS
bpy.ops.wm.open_mainfile(filepath=sys.argv[1], use_scripts=False); S = bpy.context.scene; F = FS.film(); n = int(sys.argv[3]) if len(sys.argv) > 3 else 3
su = next(o for o in S.objects if o.type == "LIGHT" and o.data.type == "SUN"); d = (su.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized(); dg = bpy.context.evaluated_depsgraph_get(); R = np.random.default_rng(1)
hit = lambda p, u, m: (lambda r: r[4].name if r[0] else None)(S.ray_cast(dg, p, u, distance=m))
for s in F["shots"]:
    if s["scene"] != "campus" or (sys.argv[2] != "all" and s["id"] not in sys.argv[2].split(",")): continue
    r = FS.shot_rec(s)
    for k in np.linspace(0, s["n"] - 1, n).round().astype(int):
        c = FS.camera(F, s, k); t = float(FS.rec_time(F, s, k)); o = Vector(c["pos"]); i = min(int(t * r["hz"]), len(r["people"]) - 1); b = np.array(FS.pose(r["B"]["base"], r["hz"], t)[0]); u = R.normal(size=(60, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True); T_ = {"robot": b + .33 * u}
        for j, p in enumerate(r["people"][i]): T_[f"person{j}"] = np.array([p[0], p[1], 1.0 + (p[2] if len(p) > 4 else 0)]) + u * [.22, .22, .85]
        for name, P in T_.items():
            toward = (P - P.mean(0)) @ (np.array(c["pos"]) - P.mean(0)) > 0; by = collections.Counter(); Q = P[toward]; lit = 0
            for p in Q:
                v = Vector(p) - o; h = hit(o, v.normalized(), v.length - .02); by[h] += 1; lit += hit(Vector(p) + d * .02, d, 300) is None and (p - P.mean(0)) @ np.array(d) > 0
            q = np.asarray(FS.project(c, F, P.mean(0)[None])[0]).round().tolist(); print(f"{s['id']} {k:3d} {name:8s} seen {100 * by.pop(None, 0) / len(Q):3.0f} %  sun on {100 * lit / len(Q):3.0f} %  at {q}", dict(by.most_common(3)) or "")
