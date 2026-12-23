"""Do the arms of the people go into their own clothes? Every person of people.CAST stands, walks, turns and stops; every 0.12 s the mesh that is rendered is looked at, as in verify.py ("arm / own body").
    $BPY tools/arms.py -- [degrees,degrees ..]      degrees: other angles of the upper arms than in CAST, tried for everybody"""
import os, sys, math
import bpy, numpy as np
from mathutils import Quaternion
H = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path[:0] = [H, os.path.join(H, ".."), os.path.join(H, "..", "world")]
import people as PP, verify as V
a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []; tries = [None] + [float(x) for x in (a[0].split(",") if a else [])]
bpy.ops.wm.read_factory_settings(use_empty=True); names = ["P_" + c[0] for c in PP.CAST]
with bpy.data.libraries.load(PP.LIB) as (x, y): y.collections = list(names)
data = np.load(PP.GAITS); hz = 60; t = np.arange(int(11 * hz)) / hz
for i, c in enumerate(PP.CAST):
    col = bpy.data.collections[names[i]]; PP.rebuild(col); bpy.context.scene.collection.children.link(col); arm = next(o for o in col.objects if o.type == "ARMATURE"); ob = next(o for o in col.objects if o.name.startswith("M_"))
    for m in ob.modifiers: m.show_viewport = m.type == "ARMATURE"
    bpy.context.view_layer.update(); rest = arm.matrix_world.copy(); n = len(ob.data.vertices); g = {v.index: v.name for v in ob.vertex_groups}; ar, tr = np.zeros(n, bool), np.zeros(n, bool)
    for v in ob.data.vertices:
        if v.groups: b = g[max(v.groups, key=lambda x: x.weight).group]; ar[v.index] = any(w in b for w in ("Forearm", "Hand", "Finger")); tr[v.index] = any(w in b for w in ("Pelvis", "Spine", "Thigh"))
    ob.data.calc_loop_triangles(); T = np.empty(3 * len(ob.data.loop_triangles), np.int32); ob.data.loop_triangles.foreach_get("vertices", T); T = T.reshape(-1, 3); T = T[tr[T].all(1)]; ob.data.materials.clear(); o_ = []
    speed = np.interp(t, [0, 1.8, 2.3, 6.5, 7, 11], [0, 0, 1.2, 1.2, 0, 0]); way = np.cumsum(speed) / hz; yaw = np.interp(way, [0, 2, 3, 9], [0, 0, 1.2, 1.2]); x = np.cumsum(speed * np.cos(yaw)) / hz; y = np.cumsum(speed * np.sin(yaw)) / hz
    for d in tries:
        w = PP.Walker(arm, (*c[:4], *([d] if d is not None else c[4:5])), data, None, seed=i); A = w.solve(np.c_[x, y, 0 * x, yaw, speed], hz, np.c_[x + 5 * np.cos(yaw), y + 5 * np.sin(yaw), 0 * x + .4]); worst = (0, 0); k0 = {}
        for k in range(0, len(t), 7):
            for b, v in A["bones"].items(): pb = arm.pose.bones[b]; pb.rotation_mode = "QUATERNION"; pb.rotation_quaternion = v if v.ndim == 1 else v[k]
            arm.matrix_world = rest; bpy.context.view_layer.update(); e = ob.evaluated_get(bpy.context.evaluated_depsgraph_get()); me = e.to_mesh(); q = np.empty(3 * len(me.vertices)); me.vertices.foreach_get("co", q); M = np.array(ob.matrix_world); q = q.reshape(-1, 3)[:n] @ M[:3, :3].T + M[:3, 3]; e.to_mesh_clear()
            p, at = V.within(q[ar], V.Mesh("own", "", q, T, "")); worst = max(worst, (float(p), round(float(t[k]), 2)))
            s = "stands" if speed[k] < .05 else "walks"; k0[s] = max(k0.get(s, 0), float(p))
        o_.append(f"{'CAST' if d is None else d}: {1e3 * worst[0]:.0f} mm at {worst[1]} s (" + ", ".join(f"{s} {1e3 * z:.0f}" for s, z in k0.items()) + ")")
    print(f"ARMS {i} {c[0]} {c[1]} {c[2]} {c[4:]}: " + " | ".join(o_), flush=True); bpy.context.scene.collection.children.unlink(col)
