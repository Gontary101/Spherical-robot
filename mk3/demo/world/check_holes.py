"""Can a camera of the film look through the world?   <bpy python> check_holes.py [scene.blend] [degrees between rays, 1.0; three times that on the ways] [park]

From every camera of film/film.json (start, middle and end of its path; all round where the recording does not exist yet), from the picture WIDE and from
every fifth metre where the robot has room to stand (0.45 m and 1.5 m over the ground) rays go out in all directions. A hole is
    a ray below the horizon that hits nothing, or
    a ray that gets under the ground (material "pit" of the soil), or
    five rays side by side that hit the back of a face from the inside of a shell: it is open somewhere, or
    a point of the ground, looked at from straight above every 3 cm (out/visible.npz), with nothing over the soil pit, that can be seen from one of the places.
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
MEANT = {(2.70, 2.92, 2.28, 2.80): "slots of the street gully"}
UNSEEN = {(-20.0, -6.4, -48.0, 48.0): "behind the garden wall across the street: no ground was built there",              # open, and why it stays so while no film camera sees it
          (8.5, 30.1, -48.0, -27.0): "back yards behind the houses in the south: no ground was built there; at y -27.2 the 2 to 6 mm behind the plaster of the passage",
          (8.5, 30.1, 47.0, 48.0): "back yards at the north end: no ground was built there",
          (9.5, 9.75, 0.78, 0.82): "15 mm inside the wall between cheek and terrace, closed on both faces and by the coping",
          (13.5, 19.5, -12.52, -12.48): "1 to 6 mm behind the front of the cafe", (20.0, 26.0, -5.02, -4.98): "1 to 6 mm behind the plaster of the lobby",
          (20.0, 26.0, 0.7, 2.62): "1 to 6 mm behind the plaster of the lobby", (26.0, 30.1, 0.9, 2.1): "corridor to the back door of the library: only its collision shapes exist, no floor was built",
          (41.0, 46.5, -12.0, 30.1): "bed of the brook in the park, where the lawn ends short of it"}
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
                    prefix = "studio " if s.get("scene") == "studio" else ""
                    pos = FS.numbers(s["camera"])["pos"]
                    for u in (0., .5, 1.):
                        out.append((f"{prefix}{s['id']} (no recording, {u:g})", np.asarray(FS.val(pos, u), float)))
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


def surface(Z, x, y, look, top):
    """Height of the highest visible surface below top[i, j] at the columns look[i, j] of the grid x[i], y[j], triangle by triangle, exactly at the column; -9: none
    down to 0.3 m under the street (the soil pit lies lower still). Z: triangles (n, 3, 3) of every object."""
    out, d = np.full(look.shape, -9.0), x[1] - x[0]
    N = np.zeros((look.shape[0] + 1, look.shape[1] + 1), int)              # how many columns lie in a rectangle of the grid
    N[1:, 1:] = look.cumsum(0).cumsum(1)
    for T in Z:
        lo, hi = T.min(1), T.max(1)
        a, b = np.ceil((lo[:, :2] - (x[0], y[0])) / d).astype(int).clip(0, look.shape), (np.floor((hi[:, :2] - (x[0], y[0])) / d).astype(int) + 1).clip(0, look.shape)
        k = (b > a).all(1) & (hi[:, 2] > -0.3)
        k[k] = N[b[k, 0], b[k, 1]] - N[a[k, 0], b[k, 1]] - N[b[k, 0], a[k, 1]] + N[a[k, 0], a[k, 1]] > 0
        T, a, m = T[k].astype(float), a[k], (b - a)[k]
        num = m.prod(1)
        for c in np.array_split(np.arange(len(T)), int(num.sum() // 3_000_000) + 1) if len(T) else []:
            r = np.repeat(c, num[c])
            q = np.arange(len(r)) - np.repeat(np.cumsum(num[c]) - num[c], num[c])
            i, j = a[r, 0] + q // m[r, 1], a[r, 1] + q % m[r, 1]
            s = look[i, j]
            r, i, j = r[s], i[s], j[s]
            A, B, C, px, py = T[r, 0], T[r, 1], T[r, 2], x[i], y[j]
            e = (B[:, 0] - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (B[:, 1] - A[:, 1])
            with np.errstate(divide="ignore", invalid="ignore"):
                u = ((px - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (py - A[:, 1])) / e
                w = ((B[:, 0] - A[:, 0]) * (py - A[:, 1]) - (px - A[:, 0]) * (B[:, 1] - A[:, 1])) / e
                z = A[:, 2] + u * (B[:, 2] - A[:, 2]) + w * (C[:, 2] - A[:, 2])
                s = (u >= 0) & (w >= 0) & (u + w <= 1) & (z > -0.3) & (z < top[i, j])
            np.maximum.at(out, (i[s], j[s]), z[s])
    return out


def walled(x, y):
    """Inside a wall of the terrace or a cheek of the stairs, whose faces stand WALL_IN behind the outline (ground.walls)."""
    g = L.WALL_IN
    R = [(x0 + g, x1 - g, y0 + 0.001, y1 - 0.001) for _, x0, x1, y0, y1, *_z in L.WALLS] + [(L.CHEEKS["x0"] + g, L.CHEEKS["x1"] - g, y0 + g, y1 - g) for y0, y1 in L.CHEEKS["y"]]
    X, Y = x[:, None], y[None]
    return np.any([(X > a - 5e-4) & (X < b + 5e-4) & (Y > c - 5e-4) & (Y < e + 5e-4) for a, b, c, e in R], 0)


def ground(path, d=0.03):
    """Looks straight down on every 3 cm of the whole quarter where no wall, house or leg stands: a single column that meets nothing but the soil pit is an
    opening, if a square of 10 mm round it is open as well; else it is a joint, dark in the street too.
    Prints a spot a line: [columns, x0, x1, y0, y1, [middles of open squares, at the height of the rim]]."""
    from scipy import ndimage as ND
    V = np.load(path)
    Z = [V[f"{n}|v"][V[f"{n}|f"]] for n in V["names"]]
    xs, ys, H, occ, _ = Q.raster(d, 0.05)
    look, h, shut, at = ~occ & (H > -0.9), ND.maximum_filter(H, 3) + 0.15, np.zeros(H.shape, bool), np.full((*H.shape, 2), np.nan)
    for k in (-1, 0, 1):                                     # three times, 10 mm on: no straight slit of 10 mm along the walls can lie between the columns
        x, y = xs + 0.0037 + 0.01 * k, ys + 0.0041 + 0.01 * k
        g = look & ~walled(x, y)
        g &= surface(Z, x, y, g, h) < -1
        shut |= g
        o = {(a, b): ~walled(x + a, y + b) & (surface(Z, x + a, y + b, g, h) < -1) for a in (-0.01, 0, 0.01) for b in (-0.01, 0, 0.01) if a or b}
        for a in (-0.01, 0.01):
            for b in (-0.01, 0.01):
                q = g & o[a, 0] & o[0, b] & o[a, b]
                at[q] = (0.01 * k + a / 2, 0.01 * k + b / 2)
    x, y, G = xs + 0.0037, ys + 0.0041, ~np.isnan(at[..., 0])
    ring = ND.binary_dilation(G, np.ones((5, 5))) & ~G
    z = surface(Z, x, y, ring, h)
    z = np.where(G, ND.maximum_filter(z, 7), z)              # the opening lies as high as what is round it
    lab, n = ND.label(G, np.ones((3, 3)))
    print(f"  {3 * look.sum()} columns, {(shut & ~G).sum()} in joints narrower than 10 mm, {n} open spots")
    for k, s in enumerate(ND.find_objects(lab)):
        I = np.argwhere(lab[s] == k + 1) + (s[0].start, s[1].start)
        P = I[:: max(1, len(I) // 60)]
        p = np.c_[x[P[:, 0]], y[P[:, 1]]] + at[tuple(P.T)]
        print(json.dumps([len(I), *(round(float(v), 2) for v in (x[I[:, 0].min()], x[I[:, 0].max()], y[I[:, 1].min()], y[I[:, 1].max()])),
                          [[round(float(v), 4) for v in (*q, r)] for q, r in zip(p, z[tuple(P.T)]) if r > -1]]))


def floor_rectangle(triangles, x0, x1, y0, y1, tol=1e-5):
    """Check exact coverage of a rectangular floor made from two triangles."""
    P = np.asarray(triangles, dtype=float)
    if P.shape != (2, 3, 3) or not np.isfinite(P).all():
        return False
    corners = np.array([[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]])
    distance = np.linalg.norm(P[:, :, None, :] - corners, axis=-1)
    if distance.min(axis=2).max() > tol:
        return False
    a, b = [set(row) for row in distance.argmin(axis=2)]
    if len(a) != 3 or len(b) != 3 or (a & b) not in ({0, 2}, {1, 3}):
        return False
    orientation = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])[:, 2]
    return bool((orientation > 0).all())


def check_studio_floor(scene, graph):
    """Check the workshop slab directly in the evaluated Blender mesh."""
    from workshop import X0, X1, Y0, Y1
    obj = scene.objects["studio_floor"]
    if obj.hide_render or obj.type != "MESH":
        raise RuntimeError("no visible studio floor")
    floor = obj.evaluated_get(graph)
    floor.data.calc_loop_triangles()
    triangles = [[tuple(floor.matrix_world @ floor.data.vertices[i].co) for i in t.vertices]
                 for t in floor.data.loop_triangles]
    if not floor_rectangle(triangles, X0, X1, Y0, Y1):
        raise RuntimeError("studio floor does not cover the room")
    return f"studio floor covers [{X0}, {X1}] x [{Y0}, {Y1}] m"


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
        if os.environ.get("ONLY") == "ground":
            break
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

    if not V:
        raise RuntimeError("no cameras checked")
    workshop_only = all(n.startswith("studio ") for n, _ in V)
    if workshop_only:
        if "studio" not in layers or layers["studio"].exclude or any(
                o.type == "MESH" for o in bpy.data.collections["campus"].all_objects):
            raise RuntimeError("an isolated workshop is required for a studio-only check")
        if not rays:
            raise RuntimeError("studio checks require the camera rays")
        print(f"studio rays {rays}")
        studio_ground = check_studio_floor(S, dg)

    # the ground from straight above, every 3 cm: one open column is enough
    for n, c in layers.items():
        if n in ("studio", "campus"):
            c.exclude = n == "studio"
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()

    def seen(p, q):
        """Can one look from p at the point q of an opening? (aimed 3 mm over its rim: through a crack of a millimetre under a wall nobody sees anything)"""
        p, q = Vector(p), Vector((q[0], q[1], q[2] + 3e-3))
        u, left = (q - p).normalized(), (q - p).length - 5e-4
        for _ in range(24):
            ok, loc, _, idx, ob, _ = S.ray_cast(dg, p, u, distance=left)
            if not ok:
                return True
            me = ob.evaluated_get(dg).data
            if not THROUGH.search(me.materials[me.polygons[idx].material_index].name if me.materials else ""):
                return False
            left -= (loc - p).length + 2e-4
            p = loc + u * 2e-4
        return False
    f = os.environ.get("GROUND")                             # a list made elsewhere: python3 check_holes.py ground visible.npz > file
    if workshop_only:
        T = studio_ground
    else:
        T = open(f).read() if f else subprocess.run(["python3", os.path.abspath(__file__), "ground"], capture_output=True, text=True, check=True).stdout
    print(T.splitlines()[0])
    openings = []
    for num, x0, x1, y0, y1, P in (json.loads(q) for q in T.splitlines()[1:]):
        see = collections.Counter()
        for name, p in V:
            if not name.startswith("studio") and P:
                see[name] = sum(math.dist(p, q) < 40 and seen(p, q) for q in P)
        see = +see
        why, far = (next((w for (a, b, c, d), w in table.items() if a <= x0 and x1 <= b and c <= y0 and y1 <= d), None) for table in (MEANT, UNSEEN))
        film = {k: v for k, v in see.items() if not k.startswith("way")}
        print(f"  open ground x {x0} to {x1}, y {y0} to {y1}, {num} columns: " + (f"meant so: {why}" if why else f"line of sight from {len(film)} film cameras {film if film else ''} and {len(see) - len(film)} other places" + (f"; {far}" if far and not film else "")))
        if film and not why:
            openings.append((x0, x1, y0, y1))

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
    print("RESULT", "PASS" if not K and not openings else "FAIL", f"holes: {len(V)} places, {len(K)} kinds of holes, {len(openings)} openings in the ground")
    return bool(K or openings)


if __name__ == "__main__":
    if sys.argv[1:2] == ["ground"]:                          # check_holes.py ground [visible.npz] > file
        sys.exit(ground(*(sys.argv[2:] or [os.path.join(HERE, "out", "visible.npz")])))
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
