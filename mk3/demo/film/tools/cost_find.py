"""Where the time of a frame goes, and what a saving changes in the picture.   FILM=.. CAMPUS=.. FILM_DEVICE=GPU python tools/cost_find.py ...
    parts <shot> <frame> [seconds]              parts of the picture painted plain grey, one after the other: what their materials cost
    same <shot> <frame> <seconds> <settings> .. whole frames as in the film against the reference (first: as it is, twice with other seeds). Settings: noise=.02,spp=192,tree=0,sun=1,bevel=0,out=1,rest=1
"""
import collections
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blender_film as BF  # noqa: E402
import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Vector  # noqa: E402

T0 = time.time(); F = BF.FS.film(); s = BF.FS.shot(F, sys.argv[2]); k = int(sys.argv[3]); limit = float(sys.argv[4]) if len(sys.argv) > 4 else 1000; q = BF.Q["final"]
S, act = BF.load_shot(F, s, q, os.cpu_count()); c = S.cycles; lamps = [o for o in S.objects if o.type == "LIGHT" and not o.hide_render]; OUT = os.path.join(BF.FS.OUT, "find"); os.makedirs(OUT, exist_ok=True)
act.overlays.update(k); act.goto(S, k); BF.lens(F, s, S, k); say = lambda *a: print(*a, f" ({time.time() - T0:.0f} s)", flush=True)


def pic(name, seed, spp):
    c.seed, c.samples = seed, spp; p = os.path.join(OUT, name + ".exr"); t = time.time(); BF.render(p); t = time.time() - t; im = bpy.data.images.load(p); w, h = im.size; a = np.empty(w * h * im.channels, np.float32); im.pixels.foreach_get(a); bpy.data.images.remove(im); return np.log2(np.maximum(a.reshape(h, w, -1)[..., :3], 0) + .01), t


if sys.argv[1] == "parts":
    cam = BF.FS.camera(F, s, k); dg = bpy.context.evaluated_depsgraph_get(); kind = lambda o: "robot" if o in dyn and not any(o in a["meshes"] for a in act.people) else "people" if o in dyn else "leaves" if o.name.startswith(("shoot", "ivy", "sedge", "fescue", "heather", "meadow", "reed", "tree", "park_tree", "plant")) or "rig" in o else None
    dyn = set(act.dynamic); hit = collections.Counter(); mats = collections.defaultdict(collections.Counter); flat = collections.defaultdict(list)
    for y in np.linspace(-1, 1, 72):
        for x in np.linspace(-1, 1, 128):
            v = cam["R"] @ np.array([x * 18 / cam["lens"], y * 18 / cam["lens"] * 9 / 16, -1.0]); ok, _, n, i, o, _ = S.ray_cast(dg, Vector(cam["pos"]), Vector(v))
            if not ok: hit["sky"] += 1; continue
            g = kind(o.original) or ("ground" if n.z > .85 else "walls"); hit[g] += 1; me = o.evaluated_get(dg).data if o.type == "MESH" else None; m = me.materials[min(me.polygons[i].material_index, len(me.materials) - 1)] if me and len(me.materials) and i < len(me.polygons) else None
            if m: mats[m.original.name][g] += 1
    n = sum(hit.values()); say("share of the picture:", {a: f"{100 * b / n:.0f} %" for a, b in hit.most_common()}); group = collections.defaultdict(list)
    for m, h in sorted(mats.items(), key=lambda x: -sum(x[1].values())): group[h.most_common(1)[0][0]].append(m)
    for g, L in group.items(): say(g, [(m, f"{100 * sum(mats[m].values()) / n:.1f} %", sum(1 for _ in bpy.data.materials[m].node_tree.nodes)) for m in L[:7]])

    def grey(names, on):
        for m in names:
            t = bpy.data.materials[m].node_tree; o = next((x for x in t.nodes if x.type == "OUTPUT_MATERIAL" and x.is_active_output), None)
            if o is None: continue
            if on:
                l = o.inputs[0].links; was[m] = (l[0].from_socket if l else None, o.inputs[2].links[0].from_socket if o.inputs[2].links else None); d = t.nodes.new("ShaderNodeBsdfDiffuse"); d.name = "GREY"; d.inputs[0].default_value = (.25, .25, .25, 1); t.links.new(d.outputs[0], o.inputs[0]); [t.links.remove(x) for x in list(o.inputs[2].links)]
            else: a, b = was.pop(m); t.nodes.remove(t.nodes["GREY"]); a and t.links.new(a, o.inputs[0]); b and t.links.new(b, o.inputs[2])
    was = {}; base = None; c.use_adaptive_sampling = c.use_denoising = False

    def cost(name):
        global base
        if time.time() - T0 > limit - 55: say("no time for", name); return
        pic("x", 0, 1); fix = min(pic("x", j, 1)[1] for j in (1, 2)); (a, t1), (b, t2) = pic("x", 1, 40), pic("x", 2, 40); t = (t1 + t2) / 2 - fix; v = float(np.mean(np.minimum((a - b) ** 2, 4))) ** .5; base = base or t
        say(f"{name:26s} fixed {fix:4.1f} s; 192 samples {4.8 * t:5.1f} s (scatter {4.8 * abs(t1 - t2) / 2:.1f}), against the first {4.8 * (t - base):+5.1f} s; noise {v:.3f} stops")
    cost("as it is")
    for g in ("ground", "walls", "leaves", "robot", "people"):
        if group[g]: grey(group[g], True); cost(g + " grey"); grey(group[g], False)
    allm = [m for L in group.values() for m in L]; grey(allm, True); cost("everything grey"); grey(allm, False)
    gone = BF.out_of_sight(F, s, S, act); say(len(gone), "things out of sight hidden, of", len([o for o in S.objects if o.type == "MESH"])); cost("out of sight hidden"); c.use_light_tree = False; cost("+ no light tree"); [setattr(o, "hide_render", o.data.type != "SUN") for o in lamps]; cost("+ sun alone"); cost("the same again")
else:
    gone = []; ref = None; adapt = c.adaptive_threshold

    def setting(x):
        global gone
        d = dict(p.split("=") for p in x.split(",") if "=" in p); c.adaptive_threshold = float(d.get("noise", adapt)); c.use_light_tree = d.get("tree", "1") == "1"; [setattr(o, "hide_render", d.get("sun") == "1" and o.data.type != "SUN") for o in lamps]
        [setattr(o, "hide_render", False) for o in gone]; gone = BF.out_of_sight(F, s, S, act) if d.get("out") == "1" else []; c.adaptive_min_samples = int(d.get("min", 32)); return int(d.get("spp", q["spp"]))
    c.use_adaptive_sampling = c.use_denoising = True; pic("warm", 0, 1)
    for i, x in enumerate(["ref", "seed", *sys.argv[5:]]):
        if time.time() - T0 > limit - 100: say("no time for", x); break
        spp = setting(x); pic("warm", 0, 1); a, t = pic(f"same{i}", 7 if x == "seed" else 1000 + i if i else 3, spp); ref = a if ref is None else ref; d = np.abs(a - ref).max(-1); b = d.reshape(1080 // 8, 8, 1920 // 8, 8).mean((1, 3))
        say(f"{x:34s} {t:6.1f} s; against the reference: mean {d.mean():.4f}, 99 % below {np.percentile(d, 99):.3f}, worst 8 x 8 field {b.max():.3f} stops, brightness {float((a - ref).mean()):+.4f}; {len(gone)} hidden")
