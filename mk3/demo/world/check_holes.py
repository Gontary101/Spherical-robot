"""Can a camera of the film look through the world?   <bpy python> check_holes.py [scene.blend] [degrees between rays, 1.0; three times that on the ways] [park]

From every camera of film/film.json (start, middle and end of its path; all round where the recording does not exist yet), from the picture WIDE and from
every fifth metre where the robot has room to stand (0.45 m and 1.5 m over the ground) rays go out in all directions. A hole is
    a ray below the horizon that hits nothing, or
    a ray that gets under the ground (material "pit" of the soil), or
    five rays side by side that hit the back of a face from the inside of a shell: it is open somewhere.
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
INSIDE_OUT = {("stall2_pumpkins", "pumpkin"): "whole pumpkins with the corners in the wrong order, closed but for the ring under the stalk"}       # looked at in the picture
SHEETS = re.compile(r"leaf|leaves|needle|grass|petal|flower|ivy|moss|weed|plant|straw|twig|paper|poster|label|sticker|card|print|cloth|awning|parasol|canvas|jacket|curtain|bag|foil|net|tape|chalk|far_|sky|drill|fleece|lantern|cast_iron|zinc")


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


def ways(step=5.0, park=False):
    """Places every few metres wherever the robot has room to stand: (x, y, height of the ground)."""
    xs, ys, H, _, free = Q.raster(0.1)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    out, C = [], np.argwhere((free > Q.HALF + 0.1) & (H > -0.9) & (X > L.X_WEST + 0.4) & (np.abs(Y) < 44) & ((X < 30) | park))           # beyond, the street goes on behind the last houses as a backdrop
    C = C[np.lexsort((-free[C[:, 0], C[:, 1]].round(1), (ys[C[:, 1]] // step), (xs[C[:, 0]] // step)))]              # the freest place of every square of the grid
    for i, j in C:
        if not out or (xs[i] // step, ys[j] // step) != out[-1][3:]:
            out.append((float(xs[i]), float(ys[j]), float(H[i, j]), xs[i] // step, ys[j] // step))
    return [q[:3] for q in out]


def main(path=os.path.join(HERE, "out", "campus.blend"), deg="1.0", *more):
    import bpy
    from mathutils import Vector
    t0 = time.time()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(path), use_scripts=False, load_ui=False)
    S = bpy.context.scene
    for o in list(S.objects):                                # not there for a camera
        if o.hide_render or GREEN.match(o.name) or max(o.dimensions) < 0.25:
            o.hide_viewport = True                           # plants and small things: what is behind them is looked at too
    layers = {c.name: c for c in bpy.context.view_layer.layer_collection.children}
    f = os.environ.get("PLACES")                             # a list made elsewhere: python3 check_holes.py places > file
    T = open(f).read() if f else subprocess.run(["python3", os.path.abspath(__file__), "places", *more], capture_output=True, text=True, check=True).stdout
    V = [json.loads(q) for q in T.splitlines() if q.startswith("[")]       # Blender's Python may lack scipy
    V, fine = [(n, np.array(p)) for n, p in V], sum(not n.startswith("way") for n, _ in V)
    print(f"{len(V)} places, scene ready after {time.time() - t0:.0f} s", flush=True)

    def grid(d):
        E = [(el, a) for el in np.arange(-80, 60, d) for a in np.linspace(0, 2 * math.pi, max(1, int(360 * math.cos(math.radians(el)) / d)), endpoint=False)]
        return [(math.cos(a) * math.cos(math.radians(e)), math.sin(a) * math.cos(math.radians(e)), math.sin(math.radians(e))) for e, a in E]
    dense, coarse = grid(float(deg)), grid(3.0 * float(deg))
    bad, sheet, rays = collections.defaultdict(list), collections.Counter(), 0
    mats, dg, was, t1 = {}, None, None, time.time()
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
            print(f"  {i} places, {rays} rays, {time.time() - t1:.0f} s", flush=True)
        for u in dense if i < fine else coarse:
            u, o, far = Vector(u), Vector(p), 0.0
            for _ in range(24):
                ok, loc, nor, idx, ob, M = S.ray_cast(dg, o, u)
                rays += 1
                if not ok:
                    if u.z < -0.004:
                        bad["nothing there", "", ""].append((i, tuple(round(v, 2) for v in p + 30 * np.array(u)), 99.0, tuple(u)))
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
                hit = (i, tuple(round(v, 3) for v in loc), round(far, 1), tuple(u))
                if m == "pit" and ob.name == "earth" and far < 40:
                    w = Vector((-u.y, u.x, 0)).normalized() * 0.01                                   # narrower than 10 mm in one direction: an open joint, dark in the street as well
                    if all(any((lambda h: h[0] and h[4].name == "earth")(S.ray_cast(dg, Vector(p) + q * k, u)) for k in (-1, 1)) for q in (w, w.cross(u))):
                        bad["under the ground", ob.name, m].append(hit)
                elif nor.dot(u) > 1e-3:
                    if SHEETS.search(m) or SHEETS.search(ob.name):
                        sheet[ob.name.split(".")[0], m] += 1
                    else:
                        bad["back of a face", ob.name, m].append(hit)
                break

    def inside(p, u):
        """Is the side of the face that the camera sees the inside of a shell? Then most of what surrounds it there is seen from behind as well."""
        u, n = Vector(u), 0
        for d in ball:
            d = d if d.dot(u) < 0 else -d
            ok, _, nor, _, ob, _ = S.ray_cast(dg, Vector(p) - u * 3e-3, d)
            n += (nor.dot(d) > 0 and not SHEETS.search(ob.name)) if ok else d.z < -0.05
        return n > 0.5 * len(ball)
    g = np.random.default_rng(1).normal(size=(60, 3))
    ball = [Vector(q / np.linalg.norm(q)) for q in g]
    small, turned, out = collections.Counter(), collections.Counter(), []
    for (what, ob, m), R in bad.items():                     # rays side by side from one place are one hole
        for i in {r[0] for r in R}:
            q = [r for r in R if r[0] == i]
            U = np.array([r[3] for r in q])
            near = U @ U.T > math.cos(math.radians(1.6 * float(deg) * (1 if i < fine else 3)))
            free = set(range(len(q)))
            while free:
                todo, group = [free.pop()], []
                while todo:
                    a = todo.pop()
                    group.append(a)
                    new = [b for b in free if near[a, b]]
                    free.difference_update(new)
                    todo += new
                if what == "under the ground" and len(group) < 3:         # a joint of a few millimetres is dark in the street as well
                    small["open", "joint"] += len(group)
                elif what == "back of a face" and len(group) < 5:          # the under side of a moulding, folded in the relief of a front: thin lines, no opening
                    small[ob.split("_")[0], m] += len(group)
                elif what == "back of a face" and not any(inside(*q[g][1:4:2]) for g in group[:: max(1, len(group) // 4)]):
                    turned[ob, m] += len(group)
                else:
                    out.append((what, ob, m, V[i][0], len(group), q[group[0]][1], q[group[0]][2]))
    print(f"{rays} rays, {time.time() - t0:.0f} s; {len(sheet)} thin things seen from behind ({sum(sheet.values())} rays); single rays on folds of mouldings: {sum(small.values())}")
    if turned:
        print("wound the wrong way round, closed all the same (rays):", ", ".join(f"{a} {b} {n}" for (a, b), n in turned.most_common(12)))
    K = collections.defaultdict(list)
    for o in out:
        K[o[:3]].append(o[3:])
    for (what, ob, m) in [k for k in K if k[1:] in INSIDE_OUT]:
        print("right as it is:", ob, m + ":", INSIDE_OUT[ob, m], f"({sum(r[1] for r in K.pop((what, ob, m)))} rays)")
    far = [r for k in list(K) if k[0] == "under the ground" for r in K[k] if r[0].startswith("way") and r[3] > 15]
    if far:                                                  # an open spot of soil so far from where the robot can stand, and in no film camera's view
        print("open ground far off, seen by no film camera:", "; ".join(f"{r[2][:2]} from {r[0]}, {r[3]} m" for r in far))
        K = {k: q for k, R in K.items() if (q := [r for r in R if r not in far])}
    for (what, ob, m), R in sorted(K.items(), key=lambda q: -max(r[1] for r in q[1])):
        R.sort(key=lambda r: -r[1])
        if os.environ.get("DETAILS"):
            for r in R:
                print("   ", what, ob, m, *r)
        print(f"  {what:16s} {ob:20s} {m:16s} from {len(R)} places: " + "; ".join(f"{r[0]}: {r[1]} rays at {r[2]}, {r[3]} m" for r in R[:3]))
    print("RESULT", "PASS" if not K else "FAIL", f"holes: {len(V)} places, {len(K)} kinds of holes")
    return bool(K)


if __name__ == "__main__":
    if sys.argv[1:2] == ["places"]:
        seen = set()
        for n, p in eyes() + [(f"way ({x:.1f}, {y:.1f}) {z} m", np.array([x, y, h + z])) for x, y, h in ways(park="park" in sys.argv) for z in (0.45, 1.5)]:
            q = (n.startswith("studio"), *(round(float(v), 2) for v in p))
            if q not in seen:                                # a camera on a tripod: once
                print(json.dumps([n, [round(float(v), 4) for v in p]]))
            seen.add(q)
        sys.exit()
    r = main(*sys.argv[1:])
    sys.stdout.flush()
    os._exit(int(r))
