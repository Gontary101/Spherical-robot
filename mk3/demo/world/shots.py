"""Test pictures of the built world: raw light as OpenEXR (half, DWAA), graded afterwards like the film (film/finish.py view).

    <bpy python> shots.py <out dir> <views> [1920x1080] [samples] [scene.blend] [crop x0,x1,y0,y1]

views, separated by "|":  name of a camera of the scene (walk)  or  name;x,y,z;tx,ty,tz;lens[;f-stop]   (metres, millimetres, focus on the target)
Uses the graphics card when there is one, else two threads of the processor.
"""
import os
import sys
import time

import bpy
import mathutils

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "cloud")]


def camera(v):
    if ";" not in v:
        return v, bpy.data.objects["cam_" + v]
    n, p, t, f, *q = v.split(";")
    p, t = (mathutils.Vector([float(a) for a in s.split(",")]) for s in (p, t))
    c = bpy.data.cameras.new(n)
    c.lens, c.sensor_width, c.clip_start, c.clip_end = float(f), 36.0, 0.02, 600.0
    if q:
        c.dof.use_dof, c.dof.focus_distance, c.dof.aperture_fstop = True, (t - p).length, float(q[0])
    o = bpy.data.objects.new("shot_" + n, c)
    o.location, o.rotation_euler = p, (t - p).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(o)
    return n, o


def main(out, views, size="1920x1080", samples="192", scene=os.path.join(HERE, "out", "campus.blend"), crop=""):
    import bench
    os.makedirs(out, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(scene), use_scripts=False)
    s = bpy.context.scene
    kind, name = bench.device()
    s.cycles.device = "GPU" if kind else "CPU"
    s.cycles.denoising_use_gpu = bool(kind)
    if not kind:
        s.render.threads_mode, s.render.threads = "FIXED", 2
    print("device", kind, name, flush=True)
    s.render.resolution_x, s.render.resolution_y = map(int, size.split("x"))
    s.render.resolution_percentage, s.cycles.samples, s.render.use_persistent_data = 100, int(samples), True
    s.render.image_settings.media_type = "IMAGE"
    s.render.image_settings.file_format, s.render.image_settings.color_depth, s.render.image_settings.exr_codec = "OPEN_EXR", "16", "DWAA"
    if crop:
        s.render.use_border = s.render.use_crop_to_border = True
        s.render.border_min_x, s.render.border_max_x, s.render.border_min_y, s.render.border_max_y = map(float, crop.split(","))
    m = bench.Memory()
    m.start()
    for v in views.split("|"):
        n, s.camera = camera(v)
        inside = n.startswith("studio")
        for c, h in (("campus", inside), ("studio", not inside)):
            if c in bpy.data.collections:
                bpy.data.collections[c].hide_render = h
        s.render.filepath = os.path.join(os.path.abspath(out), n + ".exr")
        t = time.time()
        bpy.ops.render.render(write_still=True)
        print(f"{n}: {time.time() - t:.1f} s, graphics memory {m.peak} MB", flush=True)
    m.on = False


if __name__ == "__main__":
    main(*sys.argv[1:])
