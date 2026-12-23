"""The robot drawn apart (exploded view), for two pictures. For shots with "apart" (robot_shots.py).

    ROBOT=<folder with robot_layout.json, robot_build.json> python3 tools/robot_apart.py [shots]      -> robot_apart.json and film_apart.json there; exit 0: no part in another; 1: some are, listed. shots: only the cameras once more
    then, with the same ROBOT and FILM=$ROBOT/film_apart.json: render.py --shots r_apart_front,r_apart_rear

Rule: every module slides out along its own mounting direction only and stays whole, or is drawn apart itself along the axle. On the axle, from the middle outwards on both sides: trunk, drive with arm, side plate with its rim,
everything that is mounted on the plate's outer face (one layer, as it sits there, with its cables, inside the ring of light), hub, shaft, wheel; STEP between one and the next. Straight up: console and bay lid, belt panels,
mast, computer. Straight down: deck, drawers, belly pan, packs. The pieces of a ring (tyre, rim) all go the same way out along their own radius. Screws stand in full rows of at least ROW, HEAD before their holes; all others, and every
cable, stay with the part they hold on to. Labels and pads stay on their part.
Then every pair is held against each other where it hangs, with the meshes of the CAD. It is a drawing: no order of time is shown and nothing moves; the lines are not all those of the assembly."""
import hashlib
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.dirname(HERE), HERE]
import filmspec as FS  # noqa: E402
import robot_build as RB  # noqa: E402

OUT = "robot_apart.json"
GRID = .003                                                       # m: a line is free when nothing lies within one cell of this size beside it
DOT = .0016                                                       # m between the points that stand for a surface
GAP = .008, .08, .03                                              # m: at least, share of the group's size across its line, at most
HEAD = .012                                                       # m from the tip of a screw to its hole (a washer: half of that)
Y, Z = np.array([0, 1.0, 0]), np.array([0, 0, 1.0])
STEP = .042                                                       # m of air between two modules on the axle
ROW = 8                                                           # so many equal screws on one part are drawn as a row
WHOLE = r"rim|(cap|white_ring\d)_."                               # rings and what closes them: nothing hangs in their opening, they stand beyond all that came before
RING = [("tyre", r"(shell|crown_pad|side_pad)\d+_([LR])", dict(shell=.045, crown_pad=.085, side_pad=.085)), ("rim", r"(plate_rim)_([LR])\d", dict(plate_rim=.04))]      # equal pieces round the axle: each this far (m) out along its own radius, together one group on the axle
# module: (what the unit is called that a piece leaves the robot with, or the piece itself). The first that fits; what is left is "gear": it sits on the outer face of a side plate. S: left or right, by the unit's own side
ARM = r"arm_(tube|tip|hub|ring|act|plug_screw|tipplug_screw|hub_screw|detent_plunger|act_screw)_.\d*|(tip|skate|omni)_\w+"
MODULES = [("wheel", r"hemisphere .|(cap|plug|white_ring\d)_."), ("hub", r"hub core .|shaft_."), ("pack", r"battery pack .|pack_post\d_."), ("computer", r"computer|comp_\w+|dc_lead|ant_lead"), ("light", r"rim_strip_.|led_\w+_[LR]"), ("plate", r"(left|right) half.*|plate_rim_.\d|grommet_.*|post_insert\d_."),
           ("mast", r"mast|lidar_cable"), ("trunk", r"axle.*|harness_bay"), ("console", r"console"), ("bay lid", r"bay_lid"), ("panel F", r"belt panel F"), ("panel R", r"belt panel R"), ("deck", r"deck.*|harness_.*"), ("drawer F", r"front drawer"), ("drawer R", r"rear drawer"), ("belly", r"belly_pan")]
AXLE = "drive", "arm", "plate", "light", "hub", "wheel"             # from the middle outwards; the gear goes with the light, both sit as they do in the robot
FAR = dict(drive=.115)                                            # m, instead of STEP: the middle has the most to show
NEAR = dict(arm=.07)                                              # m beyond the module before, though it surrounds it: no STEP
OFF = {"console": (0, 0, .07), "bay lid": (0, 0, .07), "mast": (0, 0, .36), "panel F": (.10, 0, .41), "panel R": (-.10, 0, .41), "deck": (0, 0, -.06), "drawer F": (.03, 0, -.14), "drawer R": (-.03, 0, -.14), "belly": (0, 0, -.21)}      # m, up and down from the trunk
BESIDE = dict(pack=-.16, computer=.33)                            # m: these hang so far below or above the gear of their side
TIGHT = dict(hub=.012)                                            # m, instead of the last one of GAP


def dots(t, rng):
    """Points on the triangles, one per DOT^2, and all corners"""
    a, b, c = t[:, 0], t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]; A = np.linalg.norm(np.cross(b, c), axis=1) / 2; n = int(A.sum() / DOT ** 2) + 1; i = rng.choice(len(t), n, p=A / A.sum()); u, v = rng.random(n), rng.random(n); s = u + v > 1; u[s], v[s] = 1 - u[s], 1 - v[s]
    return np.concatenate([a[i] + u[:, None] * b[i] + v[:, None] * c[i], np.unique(t.reshape(-1, 3).round(5), axis=0)]).astype(np.float32)


def out(P, Q, d):
    """How far P has to go along d until it has passed everything of Q (list of clouds) that lies on its line (m); -1 when nothing does"""
    a = np.cross(d, [0, 0, 1.0] if abs(d[2]) < .9 else [1.0, 0, 0]); a /= np.linalg.norm(a); b = np.cross(d, a); E = np.stack([a, b], 1).astype(np.float32); d = np.asarray(d, np.float32); p = P @ E; lo = p.min(0) - 2 * GRID; hi = p.max(0) + 2 * GRID; Q = [x for x, box in Q if (y := box @ E).min(0)[0] < hi[0] and y.min(0)[1] < hi[1] and (y.max(0) > lo).all()]
    if not Q: return -1.0
    Q = np.concatenate(Q); q = Q @ E; k = ((q > lo) & (q < hi)).all(1)
    if not k.any(): return -1.0
    n = ((hi - lo) / GRID).astype(int) + 1; cell = lambda x: (lambda i: i[:, 0] * n[1] + i[:, 1])(((x - lo) / GRID).astype(int)); back = np.full(n[0] * n[1], np.inf, np.float32); np.minimum.at(back, cell(p), P @ d); top = np.full(n[0] * n[1], -np.inf, np.float32); np.maximum.at(top, cell(q[k]), Q[k] @ d)
    back = np.pad(back.reshape(n), 1, constant_values=np.inf); back = np.min([np.roll(back, (i, j), (0, 1)) for i in (-1, 0, 1) for j in (-1, 0, 1)], axis=0)[1:-1, 1:-1]; s = (top.reshape(n) - back)[np.isfinite(back) & np.isfinite(top.reshape(n))]
    return float(s.max()) if len(s) else -1.0


class Apart:
    def __init__(self):
        self.B = RB.Build(); self.plan = json.load(open(os.path.join(FS.ROBOT, RB.OUT))); self.P, self.U = self.plan["pieces"], self.plan["units"]; rng = np.random.default_rng(1); gone = set(self.P) ^ {n for n in self.B.tri if n[-1] != "~"}
        if gone: raise SystemExit(f"NOT CHECKED: plan and layout are not of the same pieces: {sorted(gone)[:6]}")
        [(x.pop("on", None), x.update({"in": "robot"})) for n, x in self.P.items() if re.fullmatch(r"rim_strip_.|led_line_.", n)]; self.dot = {n: dots(self.B.tri[n], rng) for n in self.P}; self.on = {}; [self.on.setdefault(x["on"], []).append(n) for n, x in self.P.items() if "on" in x]; self.B.box = {n: (t.min((0, 1)), t.max((0, 1))) for n, t in self.B.tri.items()}; self.of = {n: self.module(n) for n in self.P}; self.held = self.screws(); self.tie()

    def family(self, n): return [n, *(q for m in self.on.get(n, []) for q in self.family(m))]

    def module(self, n):
        """-> (module, side) of a piece"""
        while "on" in self.P[n]: n = self.P[n]["on"]
        u, k = self.P[n]["in"], n; S = "L" if self.B.mid[n][1] > 0 else "R"
        while u != "robot": k, u = u, self.U[u]["in"]
        if "half" in k: S = "L" if "left" in k else "R"
        m = next((m for m, p in MODULES if re.fullmatch(p, k)), "gear")
        if m == "plate" and re.fullmatch(ARM, n): m = "arm"
        if m == "trunk" and self.chain(n, "mast"): m = "mast"
        if m == "trunk" and re.fullmatch("drive_[LR]", n): m = "drive"
        return m, S if m in AXLE or m in BESIDE or m == "gear" else ""

    def chain(self, n, u):
        """Is this piece in this unit, or in one of its units"""
        v = self.P[n]["in"]
        while v not in (u, "robot"): v = self.U[v]["in"]
        return v == u

    def tie(self):
        """A cable stays with the largest part of its own module that it is plugged or clamped to"""
        for n in self.B.wire:
            L = [m for l in self.B.J["links"] if n in l[:2] for m in [self.B.piece.get(l[0] if l[1] == n else l[1])] if m in self.P and m != n and m not in self.B.wire and self.of[m] == self.of[n]]
            if L and "on" not in self.P[n]: h = max(L, key=lambda m: self.B.rad[m]); self.P[n]["on"] = h; self.on.setdefault(h, []).append(n)

    def screws(self):
        """-> {screw, washer or nut: (part it sits on, line away from it, how far)}: a screw stays before its own hole"""
        B, o = self.B, {}; nut = {B.piece[j["members"][-1]]: j for j in B.J["joints"].values() if len(j["members"]) > 1 and j["members"][-1] in B.piece}
        for n in self.P:
            if B.kind[n] != "fastener" or "on" in self.P[n]: continue
            j = B.joint(n) or nut.get(n); below = re.search("_(nut|nwasher)$", n) or n in nut; M = [B.piece[m] for m in j["members"] if m in B.piece] if j else []; M = [m for m in M if B.kind[m] != "fastener"]; h = (M[-1] if below else M[0]) if M else next((m for m in B.touching(n, 9) if B.kind[m] != "fastener"), None)
            if h is None: continue
            d = np.array(j["n"], float) * (1 if below else -1) if j else np.array(self.P[n]["dir"], float); d /= np.linalg.norm(d); v = B.tri[n].reshape(-1, 3) @ d; o[n] = h, d, (HEAD / 2 if "washer" in n else HEAD if below else float(np.ptp(v)) + HEAD)
        kin = lambda n: (re.sub(r"\d+", "#", n), o[n][0].rstrip("0123456789"), tuple(np.round(o[n][1], 1))); many = {}
        for n in o: many.setdefault(kin(n), []).append(n)
        for n, (h, d, s) in o.items(): self.of[n] = self.of[h]
        return {n: (h, d, s if len(many[kin(n)]) >= ROW else 0.0) for n, (h, d, s) in o.items()}

    def unit(self, u, most=GAP[2]):
        """-> {piece: way from its place in the unit (m)} for everything in unit u"""
        G, B = {}, self.B; side = lambda n: math.copysign(1, B.mid[n][1]) * Y
        for kind, pat, far in RING:                              # the pieces of a ring, out of whichever unit they are in
            for S in "LR":
                M = [n for n in self.P if (m := re.fullmatch(pat, n)) and m[2] == S]
                if not M or {"tyre": "hemisphere " + S, "rim": "robot"}[kind] != u: continue
                w = {}
                for n in M: c = B.mid[n] * [1, 0, 1]; w.update({q: far[re.fullmatch(pat, n)[1]] * c / np.linalg.norm(c) for q in self.family(n)})
                G[kind, S] = [(max(self.late(n) for n in M), w, side(M[0]), True, kind)]
        ringed = {n for n in self.P if any(re.fullmatch(p, n) for _, p, _ in RING)}
        for n, x in self.P.items():
            if x["in"] == u and "on" not in x and n not in self.held and n not in ringed: d = x.get("dir"); G.setdefault((re.sub(r"\d+", "#", n), None if d is None else tuple(np.round(d, 2))), []).append((x.get("t", 1e9), {q: np.zeros(3) for q in self.family(n)}, d, False, n))
        for n, x in self.U.items():
            if x["in"] == u and (w := self.unit(n, most)): G[n, None] = [(x["t"], w, x["dir"], True, n)]
        at, Q = {}, []
        for _, L in sorted(G.items(), key=lambda g: (g[1][0][4] != "rim", -min(x[0] for x in g[1]))):      # in the order of the plan, backwards: what goes in first stays in the middle
            w = {k: v for x in L for k, v in x[1].items()}; name = L[0][4]; self.put(at, Q, w, [L[0][2]] if L[0][2] is not None else [side(name), Z, -Z], None if L[0][3] else name, name, most)
        if not Q: return at
        q = np.concatenate([b for _, b in Q]); lo, hi = q.min(0), q.max(0); print(f"  {u}: {len(at)} pieces, {'  '.join(f'{x:.2f}' for x in hi - lo)} m", flush=True); return at

    def put(self, at, Q, w, lines, one=None, name="", most=GAP[2]):
        """Takes a group (piece: way so far) along the shortest of these lines until it is past all that is there (Q: clouds and boxes), with its screws. one: the piece that says how wide the gap is; at, Q: take it up"""
        w = dict(w); w.update({q: w[h] + d * s for q, (h, d, s) in self.held.items() if h in w and q not in w}); c = np.concatenate([self.dot[n] + v.astype(np.float32) for n, v in w.items()]); best = None
        for d in lines:
            d = np.array(d, float); d /= np.linalg.norm(d); o = c if one is None else self.dot[one]; flat = o - np.outer(o @ d.astype(np.float32), d); s = max((float((b @ d).max()) for _, b in Q), default=0.0) - float((c @ d).min()) if re.fullmatch(WHOLE, name) else out(c, Q, d) if Q else -1.0
            s = max(s, 0) + float(np.clip(GAP[1] * np.linalg.norm(np.ptp(flat, axis=0)), GAP[0], most)) if s > 0 else 0.0; best = min(best or (9e9, 0), (s, d), key=lambda x: x[0])
        for n, v in w.items(): at[n] = v + best[0] * best[1]; q = self.dot[n] + at[n].astype(np.float32); a, b = q.min(0), q.max(0); Q.append((q, np.array([[(a, b)[i][0], (a, b)[j][1], (a, b)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])))

    def robot(self):
        """-> {piece: way from its place in the robot (m)}: the modules in one row on the axle, above the trunk and below it"""
        L, at, new = {}, {}, {}
        for n, m in self.of.items(): L.setdefault(m, []).append(n)
        for (m, S), N in L.items():                              # every module by itself
            o = {"L": Y, "R": -Y}.get(S); w = {}; u = {"wheel": "hemisphere ", "hub": "hub core ", "pack": "battery pack "}.get(m, "") + (S if m != "computer" else m); most = TIGHT.get(m, GAP[2])
            if u in self.U:
                w = self.unit(u, most); q = [self.dot[n] + v.astype(np.float32) for n, v in w.items()]; Q = [(x, np.array([[(x.min(0), x.max(0))[i][0], (x.min(0), x.max(0))[j][1], (x.min(0), x.max(0))[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])) for x in q]; rest = {}
                for n in N:
                    if n not in w and n not in self.held and "on" not in self.P[n]: rest.setdefault(re.sub(r"\d+", "#", n), []).append(n)
                for k, M in sorted(rest.items(), key=lambda x: -max(self.late(n) for n in x[1])): self.put(w, Q, {q: np.zeros(3) for n in M for q in self.family(n)}, [o], None, M[0], most)
            else:
                for n in N:
                    if n not in self.held: r = re.fullmatch(RING[1][1], n); c = self.B.mid[n] * [1, 0, 1]; w[n] = RING[1][2]["plate_rim"] * c / np.linalg.norm(c) if r else np.zeros(3)
                for n in N:
                    x = n
                    while "on" in self.P[x]: x = self.P[x]["on"]; w[n] = w[x]
            w.update({q: w[h] + d * s for q, (h, d, s) in self.held.items() if h in w and q not in w}); new[m, S] = w
        lost = set(self.P) - {n for w in new.values() for n in w}
        if lost: raise SystemExit(f"NOT CHECKED: pieces of no module: {sorted(lost)[:9]}")
        wide = lambda w, o: (min(float((self.dot[n] @ o).min() + v @ o) for n, v in w.items()), max(float((self.dot[n] @ o).max() + v @ o) for n, v in w.items()))
        for (m, S), w in new.items():
            if not S: at.update({n: v + np.array(OFF.get(m, (0, 0, 0))) for n, v in w.items()})
        for S, o in (("L", Y), ("R", -Y)):
            end = wide(new["trunk", ""], o)[1]; go = 0.0; new["light", S].update(new.pop(("gear", S), {}))
            for m in AXLE:
                if (m, S) not in new: continue
                lo, hi = wide(new[m, S], o); go = go + NEAR[m] if m in NEAR else end + FAR.get(m, STEP) - lo; end = max(end, hi + go); at.update({n: v + o * go for n, v in new[m, S].items()}); print(f"  {m} {S}: {len(new[m, S])} pieces, {go:.3f} m out, to {end:.3f}")
                if m == "light": mid = go + (lo + hi) / 2
            for m, z in BESIDE.items():
                if (m, S) in new: lo, hi = wide(new[m, S], o); at.update({n: v + o * (mid - (lo + hi) / 2) + Z * z for n, v in new[m, S].items()})
        return at

    def late(self, n):
        """When a piece leaves the robot in the plan (s before the end)"""
        x = self.P[n]; return x.get("t", 1e9)

    def check(self, at):
        """Every pair of pieces where they hang, thinner by RB.THIN: those that go through each other, after every screw has looked for its place on its line. A pair that has kept its place to each other is as in the CAD."""
        f = self.B.fcl; N = list(at); I = {n: i for i, n in enumerate(N)}; W = np.array([at[n] for n in N]); a, b = (np.array([g(self.B.tri[n].reshape(-1, 3)) for n in N]) for g in (lambda x: x.min(0), lambda x: x.max(0))); O = [f.CollisionObject(self.B.model(n), f.Transform()) for n in N]; seen = 0

        def hits(i, J):
            nonlocal seen
            J = [j for j in J if j != i and (a[i] + W[i] < b[j] + W[j]).all() and (b[i] + W[i] > a[j] + W[j]).all() and np.abs(W[i] - W[j]).max() > 1e-6]; seen += len(J); O[i].setTransform(f.Transform(np.eye(3), W[i])); o = []
            for j in J: O[j].setTransform(f.Transform(np.eye(3), W[j])); f.collide(O[i], O[j], f.CollisionRequest(), f.CollisionResult()) and o.append(j)
            return o
        moved, short = 0, []
        for n, (h, d, s) in self.held.items():
            i, k = I[n], I[h]
            if not hits(i, range(len(N))): continue
            for x in [s + .007, s + .014, s + .021, s + .028, *(s * np.array([.85, .7, .55, .4, .25, .1, 0]))]:      # a little further out, else not all the way out of its hole
                W[i] = W[k] + d * x
                if not hits(i, range(len(N))): moved += 1; x < s and short.append(n); break
        at.update({n: W[i] for n, i in I.items()}); print(f"  {moved} screws in another place on their line, {len(short)} of them not all the way out: " + " ".join(short)); return [(N[i], N[j]) for i in range(len(N)) for j in hits(i, range(i + 1, len(N)))], seen


def key(): return hashlib.sha256("".join(str(FS.sha(os.path.join(FS.ROBOT, n))) for n in ("robot.glb", "robot_layout.json", RB.OUT)).encode()).hexdigest()[:16]


VIEWS = {"r_apart_front": 27.0, "r_apart_rear": 180.0 - 27.0}      # deg between the robot's front and the camera, seen from above: the axle runs across the picture
CAMERA = 225.0, 6.0, 90.0                                         # deg from +x, deg over the horizontal, mm of lens: long, so that near and far wheel keep their sizes; low, so that the axle runs nearly level
SIZE = 3840, 1440                                                 # pixels
FILL = .91, .84, .035                                              # share of the picture's width and height; how much higher than the middle (of the height): room for the shadow below
FLOOR = .12                                                       # m between the lowest piece and the paper
PAPER = dict(colour=[.105, .106, .109], wall=4.5, sky=.08, dull={r"sbs_\w+": [.92, .42], "slide_tape_.": [1, .5]})      # a seamless sheet: linear colour; m from the middle to where it bends up; strength of the even light from all around; the battery plugs are red as the maker sells them, but a dull polycarbonate, and half a millimetre of PE film on a black sheet is grey, not white
LIGHTS = [((-52, 3.4, 3.1), (0, 0, .75), (2.8, 2.2), 180, (1, .97, .93), 110, True), ((152, 3.6, 2.5), (0, 0, .7), (3.0, .9), 520, (.95, .98, 1), 100, "belly_pan"), ((-152, 3.6, 2.1), (0, 0, .7), (3.0, .9), 460, (.95, .98, 1), 100, "belly_pan"), ((48, 4.2, 1.6), (0, 0, .7), (2.6, 2.0), 80, (.96, .98, 1), 120, True),
          ((180, 1.5, 7.0), (0, 0, 0), (10, 10), 420, (1, 1, 1), 180, False), ((180, .2, 4.5), (0, 0, 0), (2.2, 2.2), 150, (1, 1, 1), 180, False), ((180, 1.6, 4.2), (-5.0, 0, .2), (1.2, 1.2), 270, (1, 1, 1), 100, False)]
# deg from the camera's direction (minus: to its left), m from the middle, m high; what it looks at (x: towards the camera); m; W; colour; deg of its honeycomb; flags keep it off the paper (and off the belly pan: a sheet that lies flat mirrors the lamps from behind into the camera). Soft key from the upper left, an edge light from behind on both
# sides, a weak fill; then what lights the paper: a large cloth over all of it, a panel straight above (the soft shadow under the robot) and one that looks at the paper behind the robot: brighter there than in the corners


def shots():
    """Both pictures: the whole of it inside the picture, the camera as near as that allows"""
    D = json.load(open(os.path.join(FS.ROBOT, OUT))); out = []; turned = lambda a: (lambda t: np.array([[np.cos(t), np.sin(t), 0], [-np.sin(t), np.cos(t), 0], [0, 0, 1.0]]))(np.radians(a))
    if D["key"] != key(): raise SystemExit("NOT CHECKED: robot_apart.json belongs to other files: run tools/robot_apart.py")
    if D["faults"]: raise SystemExit(f"parts go through each other: {D['faults'][:6]}")
    c = np.array([[(a, b)[i][0], (a, b)[j][1], (a, b)[k][2]] for a, b in D["boxes"].values() for i in (0, 1) for j in (0, 1) for k in (0, 1)]); up = FLOOR - c[:, 2].min()
    for name, off in VIEWS.items():
        turn = CAMERA[0] - off; w = c @ turned(turn) + [0, 0, up]; a, e = np.radians(CAMERA[:2]); d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]); right = np.cross(-d, [0, 0, 1.0]); right /= np.linalg.norm(right); high = np.cross(right, -d); aim, far = (w.min(0) + w.max(0)) / 2, 8.0
        for _ in range(60):
            q = w - aim - d * far; z = -q @ d; x, y = q @ right / z, q @ high / z; aim = aim + far * ((x.min() + x.max()) / 2 * right + ((y.min() + y.max()) / 2 - FILL[2] * 36 * SIZE[1] / SIZE[0] / CAMERA[2]) * high); far *= CAMERA[2] / min(FILL[0] * 18 / np.abs(x).max(), FILL[1] * 18 * SIZE[1] / SIZE[0] / (np.ptp(y) / 2))
        pos = aim + d * far; lamps = [dict(at=(FS.STUDIO + np.array([m * np.cos(a + np.radians(g)), m * np.sin(a + np.radians(g)), h])).round(3).tolist(), to=(FS.STUDIO + np.array([to[0] * np.cos(a), to[0] * np.sin(a), to[2]])).round(3).tolist(), size=list(size), power=p, colour=list(col), spread=comb, **({"flag": True} if flag else {}), **({"but": flag} if isinstance(flag, str) else {})) for (g, m, h), to, size, p, col, comb, flag in LIGHTS]
        out.append(dict(id=name, rec="unfold", dur=round(1 / 24, 4), speed=0, scene="studio", size=list(SIZE), spp=512, note="every part drawn apart from the axle outwards", show=dict(layout=True, backdrop=dict(PAPER, facing=CAMERA[0]), apart=dict(key=D["key"], up=round(float(up), 4), turn=turn, ways=D["pieces"])),
                        camera=dict(pos=(pos + FS.STUDIO).round(4).tolist(), aim=(aim + FS.STUDIO).round(4).tolist(), lens=CAMERA[2], fstop=32, focus=round(float(far), 3), hand=0), lamps=lamps)); print(f"{name}: camera at {pos.round(2)}, {far:.2f} m away, nearest part {z.min():.2f} m, furthest {z.max():.2f} m, fills {np.ptp(x) * CAMERA[2] / 36:.2f} of the width, {np.ptp(y) * CAMERA[2] / 36 * SIZE[0] / SIZE[1]:.2f} of the height")
    json.dump(dict(fps=24, width=1920, height=1080, test=True, note="made by tools/robot_apart.py", shots=out), open(os.path.join(FS.ROBOT, "film_apart.json"), "w"))


def main():
    if "shots" in sys.argv: shots(); sys.exit(0)
    A = Apart(); at = A.robot(); bad, seen = A.check(at); box = {n: [(A.dot[n].min(0) + v).round(4).tolist(), (A.dot[n].max(0) + v).round(4).tolist()] for n, v in at.items()}; b = np.array(list(box.values())); lo, hi = b[:, 0].min(0), b[:, 1].max(0)
    json.dump(dict(key=key(), size=[lo.round(4).tolist(), hi.round(4).tolist()], pieces={n: v.round(6).tolist() for n, v in at.items()}, boxes=box, faults=bad), open(os.path.join(FS.ROBOT, OUT), "w"))
    print(f"{len(at)} pieces drawn apart, {' x '.join(f'{x:.2f}' for x in hi - lo)} m; {seen} pairs near each other, {len(bad)} go through each other {bad[:8]}")
    if bad: sys.exit(1)
    shots(); sys.exit(0)


if __name__ == "__main__": FS.checked(main)
