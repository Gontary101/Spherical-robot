"""Can a camera of the film look through the world?   <bpy python> check_holes.py [scene.blend] [degrees between rays, 1.0; three times that on the ways]

From every camera of film/film.json (start, middle and end of its path; all round where the recording does not exist yet), from the picture WIDE and from
every fifth metre where the robot has room to stand (0.45 m and 1.5 m over the ground) rays go out in all directions. A hole is
    a ray below the horizon that hits nothing, or
    a ray that hits the back of a face: there one looks into a shell that is open somewhere.
Rays go on through glass, water and what is cut out by a picture (leaves). SHEETS are thin things with two good sides. RESULT PASS / FAIL holes.
"""
import collections
import json
import math
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "film")]
import layout as L  # noqa: E402
import quarter as Q  # noqa: E402

THROUGH = re.compile(r"glass|pane|water|brook|puddle|drop|road_paint")        # materials light goes through
SHEETS = re.compile(r"leaf|leaves|needle|grass|petal|flower|ivy|moss|weed|plant|straw|twig|paper|poster|label|sticker|card|print|cloth|awning|parasol|canvas|jacket|curtain|bag|foil|net|tape|chalk|far_|sky")


GREEN = re.compile(r"fly_|weed|plant|tubplant|tree|park_tree|fallen|lit_|leaf|leaves|ivy|grass|shoot")


def eyes():
    """[(name, position)] of the film's cameras."""
    import filmspec as FS
    F, out = FS.film(), []
    for s in F["shots"]:
        for tag, k in (("start", 0), ("middle", s["n"] // 2), ("end", s["n"] - 1)):
            out.append((("studio " if s["scene"] == "studio" else "") + f"{s['id']} {tag}", np.array(FS.camera(F, s, k)["pos"], float)))
    with open(os.path.join(HERE, "..", "film", "film.json")) as f:
        for s in json.load(f)["shots"]:                      # no recording yet: the place of the camera is enough, rays go all round anyway
            if s["id"] in F["missing"]:
                if "pos" in s["camera"]:
                    out.append((f"{s['id']} (no recording)", np.array(FS.numbers(s["camera"])["pos"], float)))
                else:
                    print(f"  {s['id']}: {F['missing'][s['id']]}, and its camera follows the robot: covered by the ways only")
    return out + [("WIDE", np.array([-5.4, 1.8, 3.8]))]


def ways(step=5.0):
    """Places every few metres wherever the robot has room to stand: (x, y, height of the ground)."""
    xs, ys, H, _, free = Q.raster(0.1)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    out, C = [], np.argwhere((free > Q.HALF + 0.1) & (H > -0.9) & (X > L.X_WEST + 0.4) & (np.abs(Y) < 44))           # beyond, the street goes on behind the last houses as a backdrop
    C = C[np.lexsort((-free[C[:, 0], C[:, 1]].round(1), (ys[C[:, 1]] // step), (xs[C[:, 0]] // step)))]              # the freest place of every square of the grid
    for i, j in C:
        if not out or (xs[i] // step, ys[j] // step) != out[-1][3:]:
            out.append((float(xs[i]), float(ys[j]), float(H[i, j]), xs[i] // step, ys[j] // step))
    return [q[:3] for q in out]


def main(path=os.path.join(HERE, "out", "campus.blend"), deg="1.0"):
    import bpy
    from mathutils import Vector
    t0 = time.time()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(path), use_scripts=False, load_ui=False)
    S = bpy.context.scene
    for o in list(S.objects):                                # not there for a camera
        if o.hide_render or GREEN.match(o.name) or max(o.dimensions) < 0.25:
            o.hide_viewport = True                           # plants and small things: what is behind them is looked at too
    layers = {c.name: c for c in bpy.context.view_layer.layer_collection.children}
    V = [json.loads(q) for q in subprocess.run(["python3", os.path.abspath(__file__), "places"], capture_output=True, text=True, check=True).stdout.splitlines() if q.startswith("[")]       # Blender's Python may lack scipy
    V, fine = [(n, np.array(p)) for n, p in V], sum(not n.startswith("way") for n, _ in V)
    print(f"{len(V)} places, scene ready after {time.time() - t0:.0f} s", flush=True)

    def grid(d):
        E = [(el, a) for el in np.arange(-80, 60, d) for a in np.linspace(0, 2 * math.pi, max(1, int(360 * math.cos(math.radians(el)) / d)), endpoint=False)]
        return [(math.cos(a) * math.cos(math.radians(e)), math.sin(a) * math.cos(math.radians(e)), math.sin(math.radians(e))) for e, a in E]
    dense, coarse = grid(float(deg)), grid(3.0 * float(deg))
    bad, sheet, rays = collections.defaultdict(list), collections.Counter(), 0
    mats = {}
    dg, was, t1 = None, None, time.time()
    for i, (name, p) in enumerate(V):
        if dg is None or name.startswith("studio") != was:   # the workshop stands in its own collection at the place of the park: a shot sees one of the two
            was = name.startswith("studio")
            for n, c in layers.items():
                if n in ("studio", "campus"):
                    c.exclude = (n == "studio") != was
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            mats.clear()
        if i and i % 50 == 0 or i == fine:
            print(f"  {i} places, {rays} rays, {time.time() - t1:.0f} s, {sum(map(len, bad.values()))} rays into holes", flush=True)
        for u in dense if i < fine else coarse:
            u, o, far = Vector(u), Vector(p), 0.0
            for _ in range(24):
                ok, loc, nor, idx, ob, M = S.ray_cast(dg, o, u)
                rays += 1
                if not ok:
                    if u.z < -0.004:
                        bad["nothing there", "", ""].append((name, tuple(round(v, 2) for v in p + 30 * np.array(u)), tuple(u)))
                    break
                far += (loc - o).length
                if ob.name not in mats:
                    me = ob.evaluated_get(dg).data if ob.type == "MESH" else None
                    mats[ob.name] = (me, [m.name if m else "" for m in me.materials] if me else [])
                me, ms = mats[ob.name]
                k = me.polygons[idx].material_index if me and idx < len(me.polygons) else 0
                m = ms[k] if k < len(ms) else ""
                if THROUGH.search(m):
                    o = loc + u * 2e-4
                    continue
                back = nor.dot(u) > 1e-3
                if SHEETS.search(m) or SHEETS.search(ob.name):
                    if back:
                        sheet[ob.name.split(".")[0], m] += 1
                elif back:
                    bad["back of a face", ob.name, m].append((name, tuple(round(v, 3) for v in loc), round(far, 1)))
                break
    n = sum(map(len, bad.values()))
    print(f"{rays} rays, {time.time() - t0:.0f} s; {len(sheet)} thin things seen from behind ({sum(sheet.values())} rays)")
    for (what, ob, m), R in sorted(bad.items(), key=lambda q: -len(q[1])):
        print(f"  {what:15s} {ob:28s} {m:18s} {len(R):6d} rays from {len({r[0] for r in R})} places, e.g. " + "; ".join(f"{r[0]}: {r[1]}, {r[2] if isinstance(r[2], float) else ''}" for r in R[:: max(1, len(R) // 3)][:3]))
    print("RESULT", "PASS" if not n else "FAIL", f"holes: {len(V)} places, {len(bad)} kinds of holes, {n} rays")
    return bool(n)


if __name__ == "__main__":
    if sys.argv[1:] == ["places"]:
        for n, p in eyes() + [(f"way ({x:.1f}, {y:.1f}) {z} m", np.array([x, y, h + z])) for x, y, h in ways() for z in (0.45, 1.5)]:
            print(json.dumps([n, [round(float(v), 4) for v in p]]))
        sys.exit()
    r = main(*sys.argv[1:])
    sys.stdout.flush()
    os._exit(int(r))
