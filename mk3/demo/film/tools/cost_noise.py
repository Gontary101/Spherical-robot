"""Time AND noise of a setting: two pictures with different seeds, no denoiser; what counts is noise^2 x time (samples needed for the same picture).
    FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/cost_noise.py <shot> <frame> [seconds]          then three real frames as they are rendered for the film"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blender_film as BF  # noqa: E402
import bpy  # noqa: E402
import numpy as np  # noqa: E402

T0 = time.time(); F = BF.FS.film(); s = BF.FS.shot(F, sys.argv[1]); k = int(sys.argv[2]); limit = float(sys.argv[3]) if len(sys.argv) > 3 else 1000
S, act = BF.load_shot(F, s, BF.Q["final"], os.cpu_count()); c = S.cycles; act.overlays.update(k); act.goto(S, k); BF.lens(F, s, S, k); lamps = [o for o in S.objects if o.type == "LIGHT" and not o.hide_render]
for o in lamps: print("lamp", o.name, o.data.type, [round(x, 1) for x in o.matrix_world.translation], f"{o.data.energy:.0f}")
print("bevel", BF.RM.BEVEL, flush=True); p = os.path.join(BF.FS.OUT, "noise.exr"); base = None


def pic(seed, spp):
    c.seed, c.samples = seed, spp; t = time.time(); BF.render(p); t = time.time() - t; im = bpy.data.images.load(p); w, h = im.size; a = np.empty(w * h * im.channels, np.float32); im.pixels.foreach_get(a); bpy.data.images.remove(im)
    return np.log2(np.maximum(a.reshape(h, w, -1)[..., :3].mean(-1), 0) + .01), t


def noise(name, spp=48):
    global base
    if time.time() - T0 > limit - 330: print("no time for", name, flush=True); return
    c.use_adaptive_sampling = c.use_denoising = False; pic(0, 1); fix = pic(0, 1)[1]; a, t1 = pic(1, spp); b, t2 = pic(2, spp); t = min(t1, t2) - fix; v = float(np.median((a - b) ** 2)); m = float(np.mean(np.minimum((a - b) ** 2, 4))); e = m * t; base = base or (e, v * t, (a + b) / 2)
    print(f"{name:32s} fixed {fix:4.1f} s, {spp} samples {t:5.1f} s (scatter {abs(t1 - t2):.1f}); noise {m ** .5:.3f} stops (median pixel {v ** .5:.3f}); work for the same picture {e / base[0]:.2f} (median {v * t / base[1]:.2f}); brightness against the first {float(np.mean((a + b) / 2 - base[2])):+.3f} stops  ({time.time() - T0:.0f} s)", flush=True)


noise("light tree")
c.use_light_tree = False; noise("no light tree")
for o in lamps: o.hide_render = o.data.type != "SUN"
noise("no light tree, sun alone"); c.use_light_tree = True; noise("light tree, sun alone")
for o in lamps: o.hide_render = False
for name, tree, only in (("film as it is", True, False), ("no tree, sun alone", False, True)):
    c.use_light_tree = tree; [setattr(o, "hide_render", only and o.data.type != "SUN") for o in lamps]; c.use_adaptive_sampling = c.use_denoising = True; c.samples = BF.Q["final"]["spp"]
    for j in range(3 if tree else 2):
        if time.time() - T0 > limit - 100: break
        k += 1; t = time.time(); act.overlays.update(k); act.goto(S, k); BF.lens(F, s, S, k); c.seed = k; b = time.time(); BF.render(os.path.join(BF.FS.OUT, f"real_{'tree' if tree else 'sun'}_{k:02d}.exr")); print(f"{name}: frame {k} {time.time() - t:.1f} s ({b - t:.1f} s to set the scene), card {BF.card()} MB", flush=True)
