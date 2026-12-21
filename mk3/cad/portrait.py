"""
Photoreal pictures of the build CAD (Blender Cycles, `pip install bpy`), from mk3/out/robot.glb (mesh.py), nothing modelled here:

    python mk3/cad/portrait.py ball|open|cut|exploded|side out.jpg [--size 1920x1200] [--spp 128] [--threads 4]

ball: as it stands. open: the left wheel slid off its hub, as in service. cut: quarter section (mesh.py --cut).
exploded: every module along the axle. side: orthographic view into the left bowl, wheel off.
"""
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "demo", "film"))
OUT = os.path.join(HERE, "..", "out")


def opt(name, default):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default


def area(name, loc, target, size, watts, color=(1, 1, 1)):
    l = bpy.data.lights.new(name, "AREA")
    l.shape, l.size, l.size_y, l.energy, l.color = "RECTANGLE", size[0], size[1], watts, color
    o = bpy.data.objects.new(name, l)
    o.location = loc
    o.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(o)


def studio(floor_z):
    """Seamless warm-grey sweep, large soft key from the left, long strip lights that draw the contours, low fill."""
    n, r, y0 = 24, 1.6, 3.0
    prof = [(-8.0, floor_z), (y0, floor_z)] + [(y0 + r * math.sin(a), floor_z + r - r * math.cos(a)) for a in np.linspace(0, math.pi / 2, n)] + [(y0 + r, floor_z + 8)]
    v = [(s * 12, y, z) for y, z in prof for s in (-1, 1)]
    me = bpy.data.meshes.new("sweep")
    me.from_pydata(v, [], [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(prof) - 1)])
    for p in me.polygons:
        p.use_smooth = True
    m = bpy.data.materials.new("sweep")
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value, b.inputs["Roughness"].default_value = (.33, .325, .315, 1), .55
    me.materials.append(m)
    o = bpy.data.objects.new("sweep", me)
    bpy.context.scene.collection.objects.link(o)
    return o


def main():
    mode, path = sys.argv[1], os.path.abspath(sys.argv[2])
    w, h = (int(x) for x in opt("--size", "1920x1200").split("x"))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    S = bpy.context.scene
    col = bpy.data.collections.new("robot")
    S.collection.children.link(col)
    import robot_materials as RM
    for k in RM.LOOK.values():                                  # a new robot, not one from the street
        k["dust"] = .15 * k.get("dust", 0)
    RM.LOOK["rubber"].update(tread=False, r=.72)
    os.environ["ROBOT"] = os.path.abspath(opt("--from", os.path.join(OUT, "cut") if mode == "cut" else OUT))
    meta, parts = RM.load(os.environ["ROBOT"], col)
    body = lambda n: meta[n]["body"]
    zmin = -.297
    shift = {}
    if mode in ("open", "side"):
        for n in parts:
            if body(n) == "wheelL":
                shift[n] = Vector((.10, .62, 0)) if mode == "open" else None
    if mode == "exploded":                                     # along the axle; inside a module in the order of the parts' own distance from the middle
        for n in parts:
            y = meta[n]["centre"][1]
            k = {"wheelL": 2.6, "wheelR": 2.6}.get(body(n), 1.0)
            far = .10 if abs(y) > .060 else 0
            shift[n] = Vector((0, math.copysign(k * max(0, abs(y) - .03) * 1.6 + far * (3.2 if k > 1 else 1.6), y) if abs(y) > .03 else 0, 0))
            if body(n) in ("armF", "tipF", "armR", "tipR"):
                shift[n] = Vector((0, 0, .42)) + Vector((.12 if body(n)[-1] == "F" else -.12, 0, 0))
            if body(n) == "mast":
                shift[n] = Vector((0, 0, .75))
        zmin = -.60
    for n, d in shift.items():
        if d is None:
            parts[n].hide_render = True
        else:
            parts[n].location = d
    view = {"ball": ((-38, 13), 58, 1.75, (0, 0, -.01)), "open": ((52, 14), 55, 2.75, (.02, .24, -.03)), "cut": ((38, 20), 62, 1.75, (0, .02, 0)),
            "exploded": ((38, 18), 60, 5.2, (0, 0, .05)), "side": ((90, 0), 80, 2.2, (0, .1, 0))}[mode]
    (az, el), lens, dist, tgt = view
    az, el, dist = float(opt("--az", az)), float(opt("--el", el)), float(opt("--dist", dist))
    a, e, tgt = math.radians(az), math.radians(el), Vector(tgt)
    pos = tgt + dist * Vector((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
    sweep = studio(zmin - .001)
    sweep.rotation_euler.z = a + math.pi / 2
    R = Matrix.Rotation(a, 4, "Z")
    at = lambda x, y, z: tuple(R @ Vector((x, y, z)))           # x toward the camera, y to its right, z up
    k = dist / 1.75
    area("key", at(.6, -2.2, 2.4), tgt, (1.6, 1.6), 95 * k, (1, .97, .93))
    area("rim", at(-1.8, 1.6, 1.6), tgt, (.35, 2.4), 90 * k, (.92, .96, 1))
    area("rim2", at(-1.6, -1.8, 1.0), tgt, (.25, 2.2), 45 * k, (1, .98, .95))
    area("fill", at(2.6, 1.4, .8), tgt, (2.0, 2.0), 26 * k, (.95, .97, 1))
    area("top", at(0, .2, 2.8), tgt, (2.4, 1.0), 40 * k)
    if mode in ("open", "cut", "side", "exploded"):
        area("inside", at(2.0, -.5, 1.3), tgt, (.8, .8), 34 * k)
    W = bpy.data.worlds.new("w")
    S.world = W
    W.color = (.05, .052, .055)
    cam = bpy.data.cameras.new("cam")
    cam.lens, cam.dof.use_dof, cam.dof.focus_distance, cam.dof.aperture_fstop = lens, mode != "side", dist - .24, 11 if mode == "ball" else 16
    if mode == "side":
        cam.type, cam.ortho_scale = "ORTHO", .98
    c = bpy.data.objects.new("cam", cam)
    c.location, c.rotation_euler = pos, (tgt - pos).to_track_quat("-Z", "Y").to_euler()
    S.collection.objects.link(c)
    S.camera = c
    r = S.render
    r.engine, r.resolution_x, r.resolution_y, r.resolution_percentage = "CYCLES", w, h, 100
    r.threads_mode, r.threads = "FIXED", int(opt("--threads", 4))
    S.cycles.device, S.cycles.samples, S.cycles.use_denoising, S.cycles.denoiser = "CPU", int(opt("--spp", 128)), True, "OPENIMAGEDENOISE"
    S.cycles.max_bounces, S.cycles.transparent_max_bounces = 8, 12
    S.view_settings.view_transform, S.view_settings.look = "AgX", "AgX - Medium High Contrast"
    S.view_settings.exposure = float(opt("--ev", 0))
    r.image_settings.file_format, r.image_settings.quality, r.filepath = "JPEG", 94, path
    bpy.ops.render.render(write_still=True)
    print("wrote", path)


if __name__ == "__main__":
    main()
