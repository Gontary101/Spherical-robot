"""What the wind costs in a shot, and a clip of trees to judge the movement. Blender's python, on the graphics card:
    FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/wind_test.py cost <shot> <out dir> [seconds]
    FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/wind_test.py clip "x,y,z;tx,ty,tz;lens" <out dir> [frames] [film time] [seconds]     every frame of 24 a second, 848 x 480
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blender_film as BF  # noqa: E402
import bpy  # noqa: E402
import mathutils  # noqa: E402
import numpy as np  # noqa: E402

T0 = time.time(); mode, what, out = sys.argv[1:4]; os.makedirs(out, exist_ok=True); F = BF.FS.film()
if mode == "cost":
    limit = float(sys.argv[4]) if len(sys.argv) > 4 else 1000; s = BF.FS.shot(F, what); q = BF.Q["final"]; S, act = BF.load_shot(F, s, q, os.cpu_count()); br = act.breeze; k = [0]
    print(f"loaded after {time.time() - T0:.0f} s, main memory {BF.resource.getrusage(BF.resource.RUSAGE_SELF).ru_maxrss / 2**20:.1f} GB", flush=True)

    def frame(name, wind, spp=None, blur=True):
        t = time.time(); k[0] += 1; act.breeze = br if wind else None; S.cycles.samples = spp or q["spp"]; S.cycles.use_adaptive_sampling = not spp; S.cycles.denoising_use_gpu = True
        if wind: br.blur(blur)
        else: br.blur(False); [setattr(o.cycles, "use_motion_blur", False) for o in br.flying]
        a = time.process_time(); act.overlays.update(k[0]); act.goto(S, k[0]); b = time.time(); a = time.process_time() - a; BF.lens(F, s, S, k[0]); S.cycles.seed = k[0]; BF.render(f"{out}/{name}_{k[0]:02d}.exr")
        print(f"{name:22s} frame {k[0]:2d}  set {b - t:5.1f} s ({a:.1f} cpu)  render {time.time() - b:6.1f} s  card {BF.card()} MB", flush=True)

    # one sample: what a frame costs before the first ray counts (scene to the card, tree of boxes, denoiser)
    for name, wind, spp, blur, n in (("off_1spp", 0, 1, 0, 3), ("sharp_1spp", 1, 1, False, 2), ("blur_1spp", 1, 1, True, 2), ("off", 0, None, 0, 2), ("blur", 1, None, True, 3), ("sharp", 1, None, False, 2)):
        for _ in range(n):
            if time.time() - T0 > limit - 85: print("time is up"); sys.exit()
            frame(name, wind, spp, blur)
else:
    n, t0, limit = (int(sys.argv[4]) if len(sys.argv) > 4 else 36), (float(sys.argv[5]) if len(sys.argv) > 5 else 13.0), (float(sys.argv[6]) if len(sys.argv) > 6 else 1000)
    p, a, f = what.split(";"); p, a = (mathutils.Vector([float(x) for x in v.split(",")]) for v in (p, a)); BF.environment([]); BF.choose_scene("campus"); S = BF.setup(dict(w=848, h=480, spp=64, noise=.03), os.cpu_count())
    co = S.camera; co.location = p; co.rotation_mode = "QUATERNION"; co.rotation_quaternion = (a - p).to_track_quat("-Z", "Y"); co.data.sensor_width, co.data.lens, co.data.clip_start, co.data.clip_end = 36, float(f), .02, 500; co.data.dof.use_dof = False; S.render.motion_blur_shutter = .5
    br = BF.Breeze(F, dict(wind=t0, n=n), S, [dict(pos=p)]); air = 0
    for k in range(n):
        g = f"{out}/f{k:04d}.exr"
        if os.path.exists(g): continue
        if time.time() - T0 > limit - 25: print("time is up"); break
        t = time.time(); S.frame_set(k); air = max(air, len(br(k))); b = time.time(); S.cycles.seed = k; BF.render(g); print(f"{k} set {b - t:.1f} s render {time.time() - b:.1f} s card {BF.card()} MB, {air} leaves in the air", flush=True)
