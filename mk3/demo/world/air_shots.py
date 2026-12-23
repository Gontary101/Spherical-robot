"""Pairs of pictures with and without air (air.py), with their cost.

    <bpy python> air_shots.py <out dir> <views> <gains, 0 = none> [1920x1080] [samples] [scene.blend] [frames in a row] [stops brighter]

Views as in shots.py. Every picture is taken twice, the second with the camera moved by 1 cm: that one is what a frame of the film costs."""
import os
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "cloud")]


def main(out, views, gains="0,1", size="1920x1080", samples="192", scene=os.path.join(HERE, "out", "campus.blend"), frames="0", stops="0"):
    import air
    import bench
    import shots
    out = os.path.abspath(out)
    os.makedirs(out, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(scene), use_scripts=False)
    s = bpy.context.scene
    kind, name = bench.device()
    s.cycles.device, s.cycles.denoising_use_gpu = "GPU" if kind else "CPU", bool(kind)
    print("device", kind, name, flush=True)
    s.render.resolution_x, s.render.resolution_y = map(int, size.split("x"))
    s.render.resolution_percentage, s.cycles.samples, s.render.use_persistent_data = 100, int(samples), True
    s.render.image_settings.media_type = "IMAGE"
    s.render.image_settings.file_format, s.render.image_settings.quality = "JPEG", 95
    s.view_settings.exposure += float(stops)
    if "studio" in bpy.data.collections:
        bpy.data.collections["studio"].hide_render = True
    m = bench.Memory()
    m.start()
    for v in views.split("|"):
        n, s.camera = shots.camera(v)
        for g in map(float, gains.split(",")):
            air.remove(s)
            r = air.add(s, s.camera, gain=g, t=12.0) if g else ()
            T = []
            for i in range(2):
                s.camera.location.x += 0.01 * i
                bpy.context.view_layer.update()
                if g:
                    air.pose(s, 12.0)
                s.render.filepath = os.path.join(out, f"{n}_{g:g}.jpg")
                t = time.time()
                bpy.ops.render.render(write_still=True)
                T.append(time.time() - t)
            s.camera.location.x -= 0.01
            print(f"{n} air {g:g} {r}: first {T[0]:.1f} s, then {T[1]:.1f} s, graphics memory {m.peak} MB", flush=True)
            for k in range(int(frames) if g else 0):
                air.pose(s, 12.0 + k / 24)
                s.render.filepath = os.path.join(out, f"{n}_{g:g}_{k:03d}.jpg")
                bpy.ops.render.render(write_still=True)
    m.on = False


if __name__ == "__main__":
    main(*sys.argv[1:])
