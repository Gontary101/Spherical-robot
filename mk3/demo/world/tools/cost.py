"""What costs time in a picture: the view of a camera with parts of the world made plain grey or left out, one after the other.
   python tools/cost.py [scene.blend] ["name;x,y,z;tx,ty,tz;lens;f"] [samples]"""
import os
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "cloud")]
import bench  # noqa: E402
import shots  # noqa: E402

A = sys.argv[1:]
KERB = [q.strip() for q in open(os.path.join(HERE, "views.txt")) if q.startswith("f_kerb")][0]
bpy.ops.wm.open_mainfile(filepath=os.path.abspath(A[0] if A else os.path.join(HERE, "..", "out", "campus.blend")), use_scripts=False)
s = bpy.context.scene
s.cycles.device = "GPU" if bench.device()[0] else "CPU"
s.cycles.denoising_use_gpu = True
s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = 1920, 1080, 100
s.cycles.samples, s.cycles.use_adaptive_sampling, s.render.use_persistent_data = int(A[2]) if len(A) > 2 else 48, False, True
bpy.data.collections["studio"].hide_render = True
s.camera = shots.camera(A[1] if len(A) > 1 else KERB)[1]


def out(m):
    return next(n for n in m.node_tree.nodes if n.type == "OUTPUT_MATERIAL" and n.is_active_output)


def shot(name):
    t = time.time()
    bpy.ops.render.render()
    print(f"{name:34s} {time.time() - t:6.1f} s", flush=True)


def plain(name, mats):
    keep = []
    for m in mats:
        o = out(m)
        for q in ("Surface", "Displacement"):
            if o.inputs[q].links:
                keep.append((m, o, q, o.inputs[q].links[0].from_socket))
        for k, _, q, _ in [w for w in keep if w[0] is m]:
            m.node_tree.links.remove(o.inputs[q].links[0])
        d = m.node_tree.nodes.new("ShaderNodeBsdfDiffuse")
        d.inputs[0].default_value = (0.2, 0.2, 0.2, 1)
        m.node_tree.links.new(d.outputs[0], o.inputs["Surface"])
    shot(f"{name} grey ({len(mats)})")
    for m, o, q, f in keep:
        m.node_tree.links.new(f, o.inputs[q])


def hide(name, objs):
    objs = [o for o in objs if not o.hide_render]
    for o in objs:
        o.hide_render = True
    shot(f"{name} hidden ({len(objs)})")
    for o in objs:
        o.hide_render = False


O = {n: [m.material for m in bpy.data.objects[n].material_slots if m.material and m.material.use_nodes] for n in ("street", "setts", "pavement_slabs", "kerb", "gutter", "earth") if n in bpy.data.objects}
shot("first")
shot("as it is")
for n in O:
    plain(n, O[n])
plain("all ground", list({m for v in O.values() for m in v}))
hide("leaves of trees", [o for o in bpy.data.objects if o.type == "MESH" and ("leaves" in o.name or o.name.startswith("fly_"))])
hide("lights inside", [o for o in bpy.data.objects if o.type == "LIGHT" and o.data.type != "SUN"])
hide("lobby and things in it", [o for o in bpy.data.collections["campus"].all_objects if o.name.startswith(("lobby", "desk", "chair", "table", "prop", "lift", "arm", "coffee", "book"))])
shot("as it is")
