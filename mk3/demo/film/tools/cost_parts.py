"""Where the time of a frame goes: one thing changed at a time, at a fixed number of samples, second picture counts.
    FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/cost_parts.py <shot> <frame> [seconds] [only,these]"""
import collections
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blender_film as BF  # noqa: E402
import bpy  # noqa: E402

T0 = time.time(); F = BF.FS.film(); s = BF.FS.shot(F, sys.argv[1]); k = int(sys.argv[2]); limit = float(sys.argv[3]) if len(sys.argv) > 3 else 1000; only = sys.argv[4].split(",") if len(sys.argv) > 4 else None
S, act = BF.load_shot(F, s, BF.Q["final"], os.cpu_count()); c = S.cycles; c.use_adaptive_sampling = False; act.overlays.update(k); act.goto(S, k); BF.lens(F, s, S, k)
dg = bpy.context.evaluated_depsgraph_get(); n = collections.Counter(); tri = collections.Counter()
for i in dg.object_instances:
    if i.is_instance: n[i.parent.original.name if i.parent else "?"] += 1
    else: n["(single objects)"] += 1
print("instances", sum(n.values()), n.most_common(8)); lamps = [o for o in S.objects if o.type == "LIGHT" and not o.hide_render]; print("lamps", len(lamps), collections.Counter(o.data.type for o in lamps))
use = collections.Counter()
for m in bpy.data.materials:
    if m.users and m.node_tree:
        t, seen = [m.node_tree], set()
        while t:
            g = t.pop()
            if g in seen: continue
            seen.add(g)
            for x in g.nodes:
                if x.type in ("BEVEL", "AMBIENT_OCCLUSION", "BSDF_TRANSPARENT", "BSDF_TRANSLUCENT", "VOLUME_PRINCIPLED", "SUBSURFACE_SCATTERING", "TEX_VORONOI", "TEX_NOISE"): use[x.type] += 1
                if x.type == "GROUP" and x.node_tree: t.append(x.node_tree)
print("nodes", dict(use), flush=True)


def once(spp):
    c.samples = spp; act.goto(S, k); t = time.time(); BF.render(os.path.join(BF.FS.OUT, "profile.exr")); return time.time() - t


def shot(name):
    if only and name not in only: return
    if time.time() - T0 > limit - 60: print("time is up, not measured:", name, flush=True); return
    a = once(1); b = once(1); c1 = once(32); print(f"{name:26s} fixed {b:5.1f} s (first {a:5.1f})   32 samples {c1 - b:5.1f} s   192 samples would be {b + 6 * (c1 - b):6.1f} s   card {BF.card()} MB   ({time.time() - T0:.0f} s)", flush=True)


def bevel(on):
    for m in bpy.data.materials:
        if not m.node_tree: continue
        for x in list(m.node_tree.nodes):
            if x.type == "BEVEL" and not on:
                for l in list(x.outputs[0].links): m.node_tree.links.remove(l)


blur = [o for o in act.dynamic if o.cycles.use_motion_blur]; plants = act.breeze.plants if act.breeze else []; folk = [o for a in act.people for o in a["meshes"]] + [o for o in act.dynamic if o.type == "CURVES"]
shot("as it is")
for o in blur: o.cycles.motion_steps = 1
shot("3 moments instead of 5")
b, act.breeze = act.breeze, None; shot("+ plants stand still"); act.breeze = b
bevel(False); shot("+ no bevel (stays)")
c.use_light_tree = False; shot("light tree off"); c.use_light_tree = True
for o in lamps: o.hide_render = o.data.type != "SUN"
shot("lamps off"); [setattr(o, "hide_render", False) for o in lamps]
c.transparent_max_bounces = 6; shot("6 transparent"); c.transparent_max_bounces = 16
c.max_bounces = 5; shot("5 bounces"); c.max_bounces = 8
for o in plants: o.hide_render = True
shot("plants hidden"); [setattr(o, "hide_render", False) for o in plants]
h = [o.hide_render for o in folk]; [setattr(o, "hide_render", True) for o in folk]; shot("person hidden"); [setattr(o, "hide_render", v) for o, v in zip(folk, h)]
c.use_denoising = False; shot("no denoiser"); c.use_denoising = True
S.render.use_motion_blur = False; shot("no motion blur at all"); S.render.use_motion_blur = True
