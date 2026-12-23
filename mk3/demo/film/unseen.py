"""Where picture and physics of the town differ on purpose (scenes.json, "campus"): places no camera may show ("never_shown") and solids no part of the robot may touch while a shot runs ("never_touched").
verify.py asks both for every town shot, filmspec.fit the second one again before a final frame. Every frame, whole picture and 4 % round it. Counted as see-through: glass, plants, people, the robot, everything that moves
(it may stand elsewhere a frame later, or in the next version of the shot). Known answers first, in the same scene: cameras that must see the places, cameras that must not (test)."""
import broke  # noqa: F401  first: no error reads like a verdict
import json
import re

import numpy as np

import filmspec as FS

GLASS = re.compile(r"glass|pane|water|brook|puddle|drop|road_paint"); GREEN = re.compile(r"fly_|weed|plant|tubplant|tree|park_tree|fallen|lit_|leaf|leaves|ivy|grass|shoot"); MARGIN = 1.04      # as world/check_holes.py


def places(): return json.load(open(FS.SCENES))["campus"].get("never_shown", [])


def points(p):
    """Points on the faces of the box that a camera can look at, 20 mm in front of them (a flat box: on its upper face). Far away the grid gets wider: the same angle for the eye."""
    x, y, z = p["x"], p["y"], p["z"]; g = lambda a, b, d: np.linspace(a, b, max(2, int(round((b - a) / d)) + 1))
    if p.get("ground"): return np.array([(u, v, z[1] + .02) for v in y[0] + np.geomspace(.3, y[1] - y[0], 34) for u in g(*x, 1.0)])
    return np.array([(u, v, w) for u in (x[0] - .02, x[1] + .02) for v in g(*y, .1) for w in g(*z, .2)])


def inside(c, P):
    """Which of the points lie in the picture of camera c."""
    q = (P - c["pos"]) @ np.asarray(c["R"]); f = c["lens"] / 36 / np.maximum(-q[:, 2], 1e-6); return (q[:, 2] < -.05) & (np.abs(q[:, 0] * f) < .5 * MARGIN) & (np.abs(q[:, 1] * f) < 9 / 32 * MARGIN)


class Town:
    def __init__(self, S, moving=()):
        import bpy
        moving = set(moving); self.off = [o for o in S.objects if not o.hide_viewport and (o.hide_render or o.name in moving or GREEN.match(o.name))]      # out of the way of the rays until done()
        for o in self.off: o.hide_viewport = True
        bpy.context.view_layer.update(); self.S, self.dg, self.clear, self.known = S, bpy.context.evaluated_depsgraph_get(), {}, {}

    def done(self):
        import bpy
        for o in self.off: o.hide_viewport = False
        self.off = []; bpy.context.view_layer.update()

    def through(self, o, i):
        if o.name not in self.clear: me = o.evaluated_get(self.dg).data if o.type == "MESH" else None; self.clear[o.name] = (me, [bool(m and GLASS.search(m.name)) for m in me.materials] if me else [])
        me, m = self.clear[o.name]; k = me.polygons[i].material_index if me and any(m) and i < len(me.polygons) else 0; return bool(m) and k < len(m) and m[k]

    def sees(self, a, b):
        """Is the way from a to b free?"""
        from mathutils import Vector
        a, b = Vector(a), Vector(b); u = (b - a).normalized(); left = (b - a).length - 2e-3
        for _ in range(200):
            ok, at, _, i, o, _ = self.S.ray_cast(self.dg, a, u, distance=left)
            if not ok: return True
            if not self.through(o, i): return False
            left -= (at - a).length + 2e-4; a = at + u * 2e-4
            if left <= 0: return True
        return True                                                  # that many panes: say yes, somebody looks

    def looks(self, c, P):
        """The points of P in the picture and in sight. A camera that stays within the same 30 mm looks at each point once."""
        out, at = [], tuple(int(round(v / .03)) for v in c["pos"])
        for i in np.flatnonzero(inside(c, P)):
            k = (at, tuple(P[i]))
            if k not in self.known: self.known[k] = self.sees(c["pos"], P[i])
            if self.known[k]: out.append(P[i])
        return out


def aim(at, to, lens):
    b = np.subtract(at, to).astype(float); b /= np.linalg.norm(b); r = np.cross([0, 0, 1], b); r /= np.linalg.norm(r); return dict(pos=np.array(at, float), R=np.stack([r, np.cross(b, r), b], 1), lens=lens)


def test(T):
    """Known answers, from scenes.json beside each place: from "seen" [camera, target] it is in sight, from "hidden" it is not."""
    for p in places():
        P = points(p)
        for k in ("seen", "hidden"):
            for at, to, *w in p[k]:
                n = len(T.looks(aim(at, to, 24), P)); m = int(inside(aim(at, to, 24), P).sum()); print(f"  known answer: {p['what']}, from {at} to {to}: {n} of {m} points in the picture are in sight, must be {'some' if k == 'seen' else 'none'}", flush=True)
                if (n > 0) != (k == "seen") or k == "hidden" and not m and "turned" not in w: raise SystemExit(f"unseen.py does not see what it must see, or sees through walls: {p['what']} from {at}")


def look(F, s, S, act):
    """[(what, frame, points in sight, one of them)] of every frame that shows a place it must not show."""
    mov = {c.name for o in [*act.dynamic, *act.loose] for c in [o, *o.children_recursive]} | {o.name for p in act.people for o in p["meshes"]}; T = Town(S, mov); test(T); out = []; rays = 0
    for p in places():
        P = points(p)
        for k in range(s["n"]):
            c = FS.camera(F, s, k); I = P[inside(c, P)]; rays += len(I)
            if len(I) and (v := T.looks(c, P)): out.append((p["what"], k, len(v), tuple(float(q) for q in np.round(v[0], 2))))
    r = FS.shot_rec(s); on = 0
    for what, A in r.get("offstage", {}).items():
        x, y, h = FS.BOX[what]; q = np.array([(u, v, w) for u in np.linspace(-x, x, 4) for v in np.linspace(-y, y, 8) for w in np.linspace(.05, h, 4)])
        for k in range(s["n"]):
            p = A[min(int(round(float(FS.rec_time(F, s, k)) * r["hz"])), len(A) - 1)]
            if not p[4]: continue
            P = q + p[:3]; c = FS.camera(F, s, k); I = P[inside(c, P)]; rays += len(I); on += 1
            if len(I) and (v := T.looks(c, P)): out.append((f"the place where the {what} of the mission stands (the town has no model of it)", k, len(v), tuple(float(q_) for q_ in np.round(v[0], 2))))
    T.done()
    print(f"  {s['id']}: {len(places())} places that must not be seen{', and ' + ', '.join(r.get('offstage', {})) if on else ''}, {s['n']} frames, {rays} rays, {len(out)} frames show one", flush=True); return out


def touches(s, r):
    """[(pair, first, last)] of what touches an old wall while the shot runs. The picture has its stones up to 40 mm behind the shape."""
    q = json.load(open(FS.SCENES))["campus"].get("never_touched")
    if not q: return []
    if "touch" not in r: raise SystemExit("the recording does not say what the robot touches (record.py, since 23 December)")
    w = re.compile(q["solids"]); names = {re.sub(r"(_c\d+)+$", "", g["name"]) for g in r["geoms"]}; lost = [n for n in q["for_example"] if n not in names or not w.match(n)]
    if lost: raise SystemExit(f"unseen.py: solids of scenes.json, never_touched, that the recording does not have: {', '.join(lost)}")
    a, b = s["from"], s["from"] + s["dur"] * s["speed"]; return [(k, v[0], v[1]) for k, v in r["touch"].items() if any(w.match(x) for x in k.split(" / ")) and v[0] <= b and v[1] >= a]


def key(s): return FS.hashlib.sha1(json.dumps([places(), s["camera"], s["from"], s["dur"], s["n"], s["speed"]], sort_keys=True).encode()).hexdigest()[:12]


def main():
    """$BPY unseen.py -- [shot,shot]: the cameras alone, before a shot is verified; every frame of what has a recording, and what has none by the place of its camera, looking all round."""
    import os, sys, bpy
    import blender_film as BF
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []; F = FS.film(); raw = {s["id"]: s for s in json.load(open(os.environ.get("FILM") or os.path.join(FS.HERE, "film.json")))["shots"]}
    ids = a[0].split(",") if a else [i for i, s in raw.items() if s.get("scene", "campus") == "campus"]; FS.known(ids, list(raw))
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(FS.WORLD), use_scripts=False, load_ui=False); BF.choose_scene("campus"); bpy.context.view_layer.update(); S = bpy.context.scene; bad = left = 0

    class Nobody: dynamic, loose, parts, people = [], [], {}, []
    for i in ids:
        s = next((s for s in F["shots"] if s["id"] == i), None)
        if s:
            L = look(F, s, S, Nobody); t = touches(s, FS.rec(s["rec"])) if "touch" in FS.rec(s["rec"]) else None; bad += bool(L or t)
            for w in dict.fromkeys(x[0] for x in L): k = [x for x in L if x[0] == w]; print(f"FAIL {i}: {w}: {len(k)} frames, {k[0][1]} to {k[-1][1]}, at most {max(x[2] for x in k)} points, one at {k[0][3]}")
            for x in t or []: print(f"FAIL {i}: touches {x}")
            if t is None: left += 1; print(f"NOT CHECKED {i}: the recording does not say what the robot touches")
        elif "pos" in (c := FS.numbers(raw[i]["camera"])) and not isinstance(c["pos"], dict):
            T = Town(S); n = {p["what"]: sum(T.sees(c["pos"], q) for q in points(p)) for p in places()}; left += 1; T.done(); print(f"{i}: no recording; from its place, looking anywhere: " + "; ".join(f"{v} points in sight of {w}" for w, v in n.items()))
        else: left += 1; print(f"NOT CHECKED {i}: no recording, and its camera follows the robot")
    print(f"{bad} shots with something they must not have; {left} not checked to the end", flush=True); sys.stdout.flush(); os._exit(1 if bad else 3 if left else 0)


if __name__ == "__main__": FS.checked(main)
