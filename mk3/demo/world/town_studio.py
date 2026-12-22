"""Pictures of the town alone (town.py, walls, sky, a plain ground), to judge a front without the whole scene.

    <bpy python> town_studio.py OUTDIR "walk|main|kerbwall;4.8,8.6,.6;9.4,12.9,.7;35" [w=960 h=540 spp=32 th=2] [blend=out/town.blend]

A view is a name of VIEWS or name;camera;target;focal length in mm. With an empty list of views and blend= it only builds and saves (45 to 60 s),
for export_visible.py and check_pairs.py. Pictures are JPEG, developed like the film (settings of build_scene).
"""
import os
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
VIEWS = dict(walk=((5.3, 1.75, 0.6), (5.1, -0.6, 0.57), 32), stairs=((7.1, 1.9, 0.75), (8.6, -0.6, 0.98), 30), square=((10.2, 4.2, 2.6), (20.0, -2.0, 2.6), 24),
             south=((4.2, 1.0, 1.7), (4.0, -20, 3.2), 35), main=((12.0, -1.0, 2.7), (20.0, -7.0, 5.0), 28), west=((3, 2, 1.7), (-6.5, 4, 5), 28), cafe=((10.5, -4, 2.7), (16, -12.5, 5), 30))


def main(out, views="", *opt):
    k = dict(w="960", h="540", spp="32", th="2")
    k.update(o.split("=", 1) for o in opt)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    import bl
    import build_scene as BS
    import ground  # noqa: F401  (its materials)
    import layout as L
    import sky
    import town
    s = bpy.context.scene
    campus = bpy.data.collections.new("campus")
    s.collection.children.link(campus)
    BS.settings()
    t = time.time()
    town.build(campus)
    town.walls(campus)
    print("town", round(time.time() - t, 1), "s", sum(len(o.data.polygons) for o in campus.objects if o.type == "MESH"), "faces", flush=True)
    if "blend" in k:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(k["blend"]))
    if not views:
        return
    sky.build(campus)
    b = bl.MB(1)
    for x0, x1, y0, y1, z in ((-60, 20, -70, -12.5, L.Z1), (-60, 9, -12.5, 13, L.Z1), (9, 20, -12.5, 13, L.Z2), (-60, 9, 13, 60, L.Z1)):
        b.quad([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)], "asphalt" if "asphalt" in bl.MATS else "plinth")
    b.obj("studio_ground", campus)
    s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = int(k["w"]), int(k["h"]), 100
    s.cycles.samples, s.render.threads_mode, s.render.threads = int(k["spp"]), "FIXED", int(k["th"])
    s.render.image_settings.file_format = "JPEG"
    os.makedirs(out, exist_ok=True)
    for q in views.split("|"):
        n, *q = q.split(";")
        loc, at, f = (*[tuple(map(float, v.split(","))) for v in q[:2]], float(q[2])) if q else VIEWS[n]
        s.camera = BS.cam("studio_" + n, loc, at, f)
        s.camera.data.clip_end = 5000
        s.render.filepath = os.path.join(os.path.abspath(out), n + ".jpg")
        t = time.time()
        bpy.ops.render.render(write_still=True)
        print("view", n, round(time.time() - t, 1), "s", flush=True)


if __name__ == "__main__":
    main(*sys.argv[1:])
