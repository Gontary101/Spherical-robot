"""Looks at the soft things of drape.npz alone, in soft light: <bpy python> tools/drape_view.py <out folder> scarf jacket ..."""
import math
import os
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", "cloud")]
import drape  # noqa: E402
drape.OUT = os.path.abspath(os.environ.get("DRAPE_VIEW", drape.OUT))

VIEW = dict(scarf=((-1.7, 0.6, -0.1), (-0.05, 0, -0.42), 50), jacket=((-2.2, 0.9, 0.0), (-0.05, 0, -0.45), 50), bag=((-1.1, 0.55, 0.55), (0.0, 0, 0.19), 50), cover0=((3.6, -3.0, 1.5), (0, -0.3, 0.6), 35), cover1=((3.6, 3.0, 1.5), (0, 0.3, 0.6), 35),
            table1=((-1.0, -2.2, 0.35), (0.8, 0.4, -0.3), 40), table2=((-1.0, -2.2, 0.35), (0.8, 0.4, -0.3), 40), table3=((-1.0, -2.2, 0.35), (0.8, 0.4, -0.3), 40))
if os.environ.get("FROM"):                                   # FROM="x y z  x y z  lens": another place to look from
    q = [float(v) for v in os.environ["FROM"].split()]
    VIEW = {k: (tuple(q[:3]), tuple(q[3:6]), q[6]) for k in VIEW}
out, names = sys.argv[1], sys.argv[2:]
os.makedirs(out, exist_ok=True)
import bench  # noqa: E402
for n in names:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    V, F, UV, more = drape.load(n)
    o = drape.new(n, V, [tuple(f) for a in F for f in a])
    for p in o.data.polygons:
        p.use_smooth = True
    m = bpy.data.materials.new("m")
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.35, 0.33, 0.30, 1)
    b.inputs["Roughness"].default_value = 0.8
    o.data.materials.append(m)
    f = drape.new("floor", [(-9, -9, V[:, 2].min() - 0.001), (9, -9, V[:, 2].min() - 0.001), (9, 9, V[:, 2].min() - 0.001), (-9, 9, V[:, 2].min() - 0.001)], [(0, 1, 2, 3)])
    f.data.materials.append(m)
    s = bpy.context.scene
    w = bpy.data.worlds.new("w")
    s.world = w
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs[0].default_value = (0.5, 0.6, 0.75, 1)
    w.node_tree.nodes["Background"].inputs[1].default_value = 0.5
    l = bpy.data.lights.new("sun", "SUN")
    l.energy, l.angle = 3.5, 0.03
    lo = bpy.data.objects.new("sun", l)
    lo.rotation_euler = (math.radians(50), math.radians(-35 if n[0] != "c" else 35), 0.3)
    s.collection.objects.link(lo)
    c = bpy.data.cameras.new("c")
    p, t, c.lens = VIEW[n]
    co = bpy.data.objects.new("c", c)
    import mathutils
    co.location = p
    co.rotation_euler = (mathutils.Vector(t) - mathutils.Vector(p)).to_track_quat("-Z", "Y").to_euler()
    s.collection.objects.link(co)
    s.camera = co
    s.render.engine = "CYCLES"
    s.cycles.device = "GPU" if bench.device()[0] else "CPU"
    s.cycles.samples = 48
    s.cycles.use_denoising = True
    s.render.resolution_x, s.render.resolution_y = 1000, 640
    s.render.image_settings.file_format = "JPEG"
    s.render.filepath = os.path.join(out, n + ".jpg")
    bpy.ops.render.render(write_still=True)
