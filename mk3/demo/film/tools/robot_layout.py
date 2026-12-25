"""All parts of the robot laid out on the workshop floor (shots `parts` and `assembly`): which piece lies where, on which of its faces, and the proof that it can.

    ROBOT=<folder with robot.glb, robot.json, parts.json> python3 tools/robot_layout.py          -> robot_layout.json, out/robot_layout.png; 2 minutes, 1.5 GB; exit 1 if a rule is broken
    ... robot_layout.py check                                                                    only the proof, on the file that is there

Needs numpy, scipy, pillow. Nothing is placed by hand. The rules:
  piece     what is bought or made as one: a board with its posts, a cell with its ends (BOUGHT), a part with the inserts and nuts that are pressed into it. Every screw, washer and nut is a piece.
  cables    lie straight, the longest first; everything else keeps its shape.
  rest      a piece lies on a flat side of its convex hull over which its centre of mass stands. Of those on which it can neither roll nor tip over by itself (TIP) the one with the
            lowest centre of mass, screws on their side; of two equal ones the outside of the robot looks up.
  place     BLOCKS says what lies together, in the order of the building guide; a block is set like a paragraph: from left to right, new row when the width is full, rows spread to the full width. What belongs to
            the left wheel lies on the left, the right one as its mirror image, the body in the middle. A part that no block names stops the program.
The picture's right is the robot's -y (STUDIO axes), the picture's top its +x, as the camera of `parts` sees it."""
import json
import os
import re
import sys

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path[:0] = [FILM, HERE]
import apart  # noqa: E402
import filmspec as FS  # noqa: E402
import robot_build as RB  # noqa: E402

FILE = os.path.join(FS.ROBOT, "robot_layout.json")
TIP, GAP, FINE = 8.0, .016, .007                                 # deg: a piece stands when it would have to be tilted so far to fall over; m between big and between small pieces
BOUGHT = [(r"(.+)_(p\d|levers|blade)", r"\1"), (r"(skate)_tread(_\w+)", r"skate_core\2"), (r"(omni)_rollers(_\w+)", r"omni_plates\2"), (r"camera_front_(\w)", r"camera_\1")]      # as cad/sequence.py bought_together()


def load(robot=None):
    """-> {piece: {part: triangles at home (m)}}, parts.json, {part: name of its node in robot.glb}"""
    robot = robot or FS.ROBOT; G = apart.meshes(os.path.join(robot, "robot.glb"), True); J = json.load(open(os.path.join(robot, "parts.json"))); P = J["parts"]; own, piece = {}, {}
    by = {}
    for n, p in P.items(): by.setdefault(p[0], []).append(n)
    for node, tri in G.items():
        L = by[node]
        if node.startswith("fasteners"):                         # single screws, by their boxes
            for n, k in RB.bodies(tri, {n: P[n][5] for n in L}).items(): own[n], piece[n] = tri[k], n
        elif re.fullmatch(r"(cells|cell_ends)_.", node):         # one body for each cell, two for its ends
            for i, (c, k) in enumerate(FS.pieces(tri)): own[f"{node}#{i}"] = tri[k]
        else: own[node] = tri; piece[node] = next((re.sub(p, r, node) for p, r in BOUGHT if re.fullmatch(p, node)), P[node][8] if P[node][8] in P else node)
    for s in "LR":
        c = [n for n in own if n.startswith(f"cells_{s}#")]; T = cKDTree([own[n].reshape(-1, 3).mean(0)[[0, 2]] for n in c])
        for n in c: piece[n] = n
        for n in own:
            if n.startswith(f"cell_ends_{s}#"): piece[n] = c[T.query(((own[n].min((0, 1)) + own[n].max((0, 1))) / 2)[[0, 2]])[1]]
    for n in piece:                                              # inserts and press nuts sit in their part
        j = re.sub("_(insert|pem)$", "", n)
        if j != n and j in J["joints"]: piece[n] = J["joints"][j]["members"][-1]
    f = os.path.join(robot, "sequence.json")                     # what cad/sequence.py moves by itself is a piece of its own
    for m in [m for L in json.load(open(f))["units"].values() for m in L] if os.path.exists(f) else ():
        if m["how"] == "slide" and m["what"] in piece and piece[m["what"]] not in m.get("parts", []): piece[m["what"]] = m["what"]
    B = {n: np.array(p[5]) for n, p in P.items()}; glued = {a: b for a, b, *t in J["links"] if t and a in piece and b in piece and (t[0].startswith("pressed into its pocket") or t[0] == "structural epoxy" and (B[a][:3] >= B[b][:3] - 1e-5).all() and (B[a][3:] <= B[b][3:] + 1e-5).all())}      # glued into a part for good, inside it, or a nut pressed into its pocket: one piece with it
    f = os.path.join(robot, "joined.json"); join = glued | (json.load(open(f)) if os.path.exists(f) else {}); J["joined"] = {p: join[piece[p]] for p in piece if piece[p] in join and join[piece[p]] in piece.values()}      # what robot_build.py join wants to come in already joined to its neighbour
    for n, h in J["joined"].items(): piece[n] = h
    for n in piece:                                              # the piece of a piece
        while piece[piece[n]] != piece[n]: piece[n] = piece[piece[n]]
    out = {}
    for n in sorted(own): out.setdefault(piece[n], {})[n] = own[n]
    return out, J


def solid(tri):
    """Volume and centre of a closed mesh."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]; v = (a * np.cross(b, c)).sum(1) / 6; V = v.sum()
    return V, ((a + b + c) / 4 * v[:, None]).sum(0) / V if abs(V) > 1e-15 else tri.reshape(-1, 3).mean(0)


def centre(parts, J):
    """Centre of mass of a piece at home."""
    m = s = 0
    for n, t in parts.items():
        q = J["parts"].get(n.split("#")[0]); w, c = (q[6], np.array(q[7])) if "#" not in n else (q[6] / (39 if n[4] == "s" else 78), solid(t)[1]); w = max(w, 1e-6); m += w; s = s + w * c
    return s / m


def polygon(p):
    """Convex hull of flat points, anticlockwise; fewer than 3 or a line: as it is."""
    p = np.unique(p.round(7), axis=0)
    try: return p[ConvexHull(p).vertices]
    except Exception: return p[[p[:, 0].argmin(), p[:, 0].argmax()]] if np.ptp(p[:, 0]) > np.ptp(p[:, 1]) else p[[p[:, 1].argmin(), p[:, 1].argmax()]]


def inside(p, q):
    """How far the point q stands inside the polygon p (m), negative outside."""
    if len(p) < 3: a, b = p[0], p[-1]; u = np.clip((q - a) @ (b - a) / max((b - a) @ (b - a), 1e-12), 0, 1); return -float(np.linalg.norm(q - a - u * (b - a)))
    e = np.roll(p, -1, 0) - p; n = np.stack([-e[:, 1], e[:, 0]], 1) / np.maximum(np.linalg.norm(e, axis=1), 1e-12)[:, None]; return float(((q - p) * n).sum(1).min())


def rests(v, com, near=2e-5):
    """[(tilt that tips it over (deg), height of the centre of mass, unit vector that points down)] for every side it can lie on. `v`: the corners of the hull."""
    H = ConvexHull(v); N = H.equations[:, :3]; d = -H.equations[:, 3] - N @ com; foot = com + d[:, None] * N; o, seen = [], set()
    for i in np.argsort(d):                                      # lowest first
        n = N[i]; key = tuple(np.round(n, 3))
        if key in seen: continue
        seen.add(key); h = v @ n; on = v[h > h.max() - near]
        if np.abs(on - foot[i]).max() < 1e-9: continue
        lo, hi = on.min(0) - 1e-6, on.max(0) + 1e-6
        if (foot[i] < lo - 1e-4).any() or (foot[i] > hi + 1e-4).any(): continue
        a = np.cross(n, [1, 0, 0] if abs(n[0]) < .7 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(n, a); m = inside(polygon(np.stack([on @ a, on @ b], 1)), np.array([com @ a, com @ b]))
        if m > -1e-6: o.append((float(np.degrees(np.arctan2(m, d[i]))), float(d[i]), n))
    return o


def frame(down, v, com):
    """Rotation (rows: picture's right, top, up) of a piece that lies on `down`: its smallest rectangle parallel to the picture, long side to the right."""
    up = -down; a = np.cross(up, [1, 0, 0] if abs(up[0]) < .7 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(up, a); q = np.stack([v @ a, v @ b], 1); h = polygon(q); best = None
    for e in np.roll(h, -1, 0) - h:
        l = np.linalg.norm(e)
        if l < 1e-9: continue
        c, s = e / l; r = q @ np.array([[c, -s], [s, c]]); w, t = np.ptp(r[:, 0]), np.ptp(r[:, 1])
        if best is None or w * t < best[0] * .9995: best = (w * t, c, s, w, t)
    _, c, s, w, t = best; R = np.stack([c * a + s * b, -s * a + c * b, up])
    if t > w * 1.002: R = np.stack([R[1], -R[0], R[2]])
    r = v @ R.T; m = R @ com - (r.min(0) + r.max(0)) / 2       # the heavy end to the left and below: pieces of one kind lie the same way round
    return np.stack([-R[0], -R[1], R[2]]) if m[0] > 1e-4 or (abs(m[0]) <= 1e-4 and m[1] > 1e-4) else R


def lie(name, parts, J):
    """-> R (robot axes at home -> picture axes), contact and tilt of one piece"""
    v = np.unique(np.concatenate([t.reshape(-1, 3) for t in parts.values()]).round(6), axis=0); v = v[ConvexHull(v).vertices]; com = centre(parts, J); L = rests(v, com); q = J["parts"].get(name.split("#")[0]); out = com * [0, 1, 0] if abs(com[1]) > .03 else com
    if q and q[3] == "fastener": L = [min([x for x in L if x[0] > -.5], key=lambda x: (round(x[1], 5), -x[0]))]      # a screw lies on its side
    good = [x for x in L if x[0] > TIP] or [x for x in L if x[0] > .5] or L
    if not good: raise SystemExit(f"{name} cannot lie anywhere")
    low = min(x[1] for x in good); tip, h, down = max((x for x in good if x[1] < low + .001), key=lambda x: (round(float(-x[2] @ out), 3), x[0])); return frame(down, v, com), v, com, tip


# ------------------------------------------------------------------------------------------------- pieces as they lie
def items():
    """-> {piece: {parts, R (robot axes at home -> right, top, up of the picture), mid: what comes to (0, 0, 0), size, tip} or {parts, cable, od, size}}, meshes, parts.json"""
    G, J = load(); o = {}; far = np.diag([-1.0, 1, 1]) @ np.eye(3)
    for n, parts in sorted(G.items(), key=lambda x: partner(x[0], G) is not None):
        if n in J["cables"]:
            p, od = J["cables"][n]; l = float(np.linalg.norm(np.diff(np.array(p), axis=0), axis=1).sum()); o[n] = dict(parts=list(parts), cable=l, od=od, size=np.array([l, od, od])); continue
        R, v, com, tip = lie(n, parts, J); m = partner(n, G)
        if m and "R" in o[m]:                                    # the right one lies as the left one's mirror image, the rear one as the front one turned
            a = v; b = np.concatenate([t.reshape(-1, 3) for t in G[m].values()])
            for M, P in ((np.diag([1.0, -1, 1]), far), (np.diag([-1.0, -1, 1]), np.eye(3))):
                if cKDTree(b).query(a @ M)[0].max() < 4e-4 and cKDTree(a @ M).query(b)[0].max() < 4e-4: R = P @ o[m]["R"] @ M; tip = o[m]["tip"]; break
        r = v @ R.T; o[n] = dict(parts=list(parts), R=R, size=np.ptp(r, 0), mid=(r.min(0) + r.max(0)) / 2 * [1, 1, 0] + [0, 0, r[:, 2].min()], tip=tip, com=com)
    return o, G, J


def partner(n, G):
    """The same piece on the left (of a right one) or at the front (of a rear one)."""
    for a, b in (("R", "L"), ("R", "F")):
        m = re.sub(r"_R(?=\d|_|$)", "_" + b, n)
        if m != n and m in G: return m


class Box:
    """Pieces and where they lie: [(name, x, y, quarter turns)], middle at (0, 0), w x h."""
    def __init__(self, at, w, h): self.at, self.w, self.h = at, w, h

    def moved(self, x, y): return [(n, a + x, b + y, q) for n, a, b, q in self.at]

    def turned(self, k=1):
        c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][k % 4]; return Box([(n, c * x - s * y, s * x + c * y, (q + k) % 4) for n, x, y, q in self.at], *((self.w, self.h) if k % 2 == 0 else (self.h, self.w)))


def flat(b): return [x for y in b for x in (flat(y) if isinstance(y, (list, tuple)) else [y])]


class Desk:
    """Sets the pieces like type: rows and columns of boxes."""
    def __init__(self, I, J): self.I, self.left, self.back, self.node = I, dict.fromkeys(I), False, {n: p[0] for n, p in J["parts"].items() if p[3] == "fastener"}      # back: right to left, for the half that is the mirror image

    def one(self, n, k=0):
        self.left.pop(n); w, h = self.I[n]["size"][:2]; return Box([(n, 0, 0, 0)], w, h).turned(-k if self.back else k)

    def all(self, *pat, k=0):
        """Every piece that is left and whose name matches, in the order of the patterns, each as a box."""
        return [self.one(n, k) for p in pat for n in sorted((n for n in self.left if n not in self.node and re.fullmatch(p, n)), key=order)]

    def row(self, *b, gap=GAP, w=None, foot=False, down=False):
        """Side by side; w: spread to this width. foot: on one line instead of centred."""
        b = [x for x in flat(b) if x.w][::-1 if self.back and not down else 1]; W = sum(x.w for x in b); g = gap if w is None or len(b) < 2 else (w - W) / (len(b) - 1); h = max((x.h for x in b), default=0); x0 = -(W + g * (len(b) - 1)) / 2; o = []
        for x in b: o += x.moved(x0 + x.w / 2, (x.h - h) / 2 if foot else 0); x0 += x.w + g
        return Box(o, max(W + g * (len(b) - 1), 0), h)

    def col(self, *b, gap=GAP, h=None): return self.row(*[x.turned(1) for x in flat(b)], gap=gap, w=h, down=True).turned(-1)      # from top to bottom

    def grid(self, b, n, gap=GAP): return self.col([self.row(b[i:i + n], gap=gap) for i in range(0, len(b), n)], gap=gap)

    def flow(self, b, w, gap=FINE, fill=True):
        """Like a paragraph: the highest first, new row when the width is full; low ones stand on top of each other as long as they stay below the row's height."""
        b = sorted(b, key=lambda x: (-round(x.h, 3), -round(x.w, 3))); rows = []
        while b:
            r, W, H = [], 0, b[0].h; i = 0
            while i < len(b):
                x = b[i]
                if W + x.w <= w + 1e-9:
                    c = [b.pop(i)]; t = x.h; j = i
                    while j < len(b):
                        if t + gap + b[j].h <= H + 1e-9 and .55 * x.w <= b[j].w <= x.w + 1e-4: t += gap + b[j].h; c.append(b.pop(j))
                        else: j += 1
                    r.append(self.col(c, gap=gap, h=H if len(c) > 1 and t > .8 * H else None)); W += r[-1].w + gap
                else: i += 1
            full = W > .8 * w; rows.append(self.row(r, gap=gap, w=w if full and fill else None))
        return self.col(rows, gap=gap)

    def screws(self, pat, w, gap=.0055):
        """Fasteners whose node in robot.glb matches, sorted by size: each kind in rows, all parallel, heads on one side."""
        D = {}
        for n in [n for n in self.left if n in self.node and re.fullmatch(pat, self.node[n])]: s = self.I[n]["size"]; D.setdefault((-round(s[0], 3), -round(s[1], 3)), []).append(n)
        b = []
        for k in sorted(D):
            L = [self.one(n, 1) for n in sorted(D[k], key=order)]; m = max(1, int((w + gap) / (L[0].w + gap))); b += [self.row(L[i:i + m], gap=gap) for i in range(0, len(L), m)]
        return self.flow(b, w, gap * 1.6, fill=True) if b else Box([], 0, 0)

    @staticmethod
    def nest(*b, at=None):
        """One in the hole of the other, middle on middle (at: moved by)."""
        P = [(at or {}).get(i, (0, 0)) for i in range(len(b))]; x0, x1 = min(p[0] - x.w / 2 for p, x in zip(P, b)), max(p[0] + x.w / 2 for p, x in zip(P, b)); y0, y1 = min(p[1] - x.h / 2 for p, x in zip(P, b)), max(p[1] + x.h / 2 for p, x in zip(P, b))
        return Box([q for p, x in zip(P, b) for q in x.moved(p[0] - (x0 + x1) / 2, p[1] - (y0 + y1) / 2)], x1 - x0, y1 - y0)

    def round(self, *n):
        """Rings and arcs about the wheels' axis, one in the other round the same middle, whatever share of the circle each has."""
        if any(abs(self.I[x]["R"][2][1]) < .999 for x in n): raise SystemExit(f"{n}: one of them does not lie flat on its side")
        return self.nest(*[self.one(x) for x in n], at={i: self.I[x]["mid"][:2] for i, x in enumerate(n)})


order = lambda n: [int(x) if x.isdigit() else x for x in re.split(r"(\d+)", n)]
WIDTH, HEIGHT, SIDE, BIG = 4.36, 2.46, 1.13, .034              # m: the whole picture, the column of one wheel, the gap between groups


def compose(I, J):
    """The layout: the robot is put together facing the bottom of the picture, so its right wheel lies left and its left one right, body and arms between them."""
    D = Desk(I, J); C = []; w = WIDTH - 2 * SIDE - 2 * .06; half = (w - BIG) / 2
    for s in "RL":
        D.back = s == "L"; a = lambda *p, k=0: D.all(*[x + "_" + s for x in p], k=k); shells, pads = a(r"shell\d", k=1), a(r"side_pad\d", k=1)
        side = [D.row(shells[:5], w=SIDE), D.row(shells[5:], w=SIDE), D.row(pads[:5], w=SIDE), D.row(pads[5:], w=SIDE), D.row(a(r"crown_pad\d", r"stop_strip\d", k=1), w=SIDE)]
        # On the one-piece side plates the arch is already in plate_L/R.
        rings = [f"edge_ring_{s}", f"cap_{s}"]
        if f"rim_arch_{s}" in I: rings.append(f"rim_arch_{s}")
        ring = D.round(*rings); disc = a("disc")[0]; t = SIDE - ring.w - GAP; side.append(D.row(ring, D.col(D.row(a(r"web\d", k=1), w=t), D.row(a(r"white_ring\d", k=1), w=t), h=.9 * ring.h)))
        t = SIDE - disc.w - GAP; side.append(D.row(disc, D.col(D.row(a("plug", "hub", "shaft"), w=t), D.flow(a(r"bearing\d", r"shim\d", "vring", "circlip"), t), D.screws(f"fasteners_wheel_(wheel{s}).*", t), h=.94 * disc.h))); C.append(D.col(side, h=HEIGHT))
    arm, bay, big, star, pack = [], [], [], [], []
    for e, s in (("F", "R"), ("R", "L")):
        D.back = s == "L"; a = lambda *p, k=0: D.all(*[x.replace("*", e) for x in p], k=k); b = lambda *p, k=0: D.all(*[x + "_" + s for x in p], k=k)
        x = [D.col(a("arm_tube_*", "arm_tip_*")), a("arm_act_*", "arm_ring_*", "arm_hub_*"), D.col(a(r"skate_core_*\d", r"omni_plates_*\d"))]; t = half - sum(y.w + GAP for y in flat(x)); arm.append(D.row(x, D.flow(a(r"arm_\w+_*\d?", r"(tip|skate|omni)_\w+_*\d?") + [D.screws(f"fasteners_arm_(arm|tip){e}.*", .9 * t)], t), w=half))
        bay.append(D.flow(a("belt_panel_*", "bay_*", "drawer_*", "drawer_face_*", "slide_tape_*", "bulkhead_*", "camera_*", "cam_window_*", r"latch_*", r"latch_\w+_*\d?", r"speaker_*", r"cargo_label_*", r"light_\w+_*\d", r"gland_*"), half))
        big.append(D.round("rim_strip_" + s, "plate_" + s)); star.append(D.round("led_line_" + s, "star_" + s))
        c = D.grid(D.all(rf"cells_{s}#\d+"), 10, .004); pack.append(D.row(D.col(b("pack_frame", "pack_floor", "pack_window")), D.col(b("holder_in", "holder_out", "strips_in", "strips_out")), D.col(c, D.flow(b("bms", r"pack_\w+", r"tail_\w+", "guard"), c.w))))
    D.back = False; loop = [D.nest(*D.all("minus_" + s), *D.all("snout_" + s)) for s in "RL" if "R" in I["minus_" + s]]; mid = w - 2 * max(x.w for x in big + star) - 2 * BIG; f = D.flow(loop + D.all(".*") + [D.screws(".*", .5 * mid)], mid, gap=.01)
    body = D.col(D.row(arm, gap=BIG), D.row(bay, gap=BIG), D.row(D.col(big[0], star[0], gap=BIG), f, D.col(big[1], star[1], gap=BIG), w=w), D.row(pack, w=w), h=HEIGHT); return D.row(C[0], body, C[1], gap=.06), D


def fit(I, J):
    """The picture as it is, 4.36 x 2.46 m; if the CAD has more parts than fit, up to 8 % larger, same proportions (robot_cut.py opens the lens by as much; the workshop is free 0.35 m further on all sides)."""
    global WIDTH, HEIGHT
    w, h = WIDTH, HEIGHT
    for k in np.arange(1, 1.081, .01):
        WIDTH, HEIGHT = k * w, None; free = compose(I, J)[0].h
        if free <= k * h: HEIGHT = k * h; return compose(I, J)
    raise SystemExit(f"the parts need {free:.2f} m of height, there are {k * h:.2f}: compose() needs a rule for the new ones")


def draw(B, I, G, J, path, s=800):
    from PIL import Image, ImageDraw
    im = Image.new("RGB", (int(B.w * s) + 80, int(B.h * s) + 80), (176, 176, 174)); d = ImageDraw.Draw(im); X, Y = im.width / 2, im.height / 2; own = lambda n: RGB.get(J["parts"][n.split("#")[0]][4], (150, 150, 150))
    for n, x, y, q in B.at:
        c, t = [(1, 0), (0, 1), (-1, 0), (0, -1)][q]
        if "R" not in I[n]: w, h = I[n]["cable"] * s / 2, max(I[n]["od"] * s / 2, .6); w, h = (h, w) if q % 2 else (w, h); d.rectangle([X + x * s - w, Y - y * s - h, X + x * s + w, Y - y * s + h], fill=(200, 90, 20)); continue
        P = []
        for p in I[n]["parts"]:
            r = (G[n][p].reshape(-1, 3) @ I[n]["R"].T - I[n]["mid"]).reshape(-1, 3, 3); z = np.cross(r[:, 1] - r[:, 0], r[:, 2] - r[:, 0]); a = z[:, 2] / np.maximum(np.linalg.norm(z, axis=1), 1e-12); k = np.flatnonzero(a > .02); P += [(r[i][:, 2].mean(), r[i], a[i], own(p)) for i in k]
        for _, r, a, col in sorted(P, key=lambda e: e[0]): d.polygon([(X + (x + c * u - t * v) * s, Y - (y + t * u + c * v) * s) for u, v in r[:, :2]], fill=tuple(int(g * (.45 + .55 * a)) for g in col))
    im.save(path)


RGB = dict(rubber=(45, 45, 48), tyre=(40, 40, 42), nylon=(70, 72, 76), alu=(205, 207, 210), alu_dark=(60, 62, 66), steel=(170, 170, 172), brass=(200, 160, 80), cap=(40, 42, 46), motor=(50, 50, 54))

def spin(q): return np.array([[(1, 0, -1, 0)[q % 4], (0, -1, 0, 1)[q % 4], 0], [(0, 1, 0, -1)[q % 4], (1, 0, -1, 0)[q % 4], 0], [0, 0, 1]], float)


def write(B, I, G, J):
    """robot_layout.json: piece -> its parts and where it lies: a point x of the robot (axes and origin of the CAD, m) lies at R x + p, in m from the middle of the picture on the floor,
    axes as in the workshop (x: the top of the picture, y: its left, z up). A cable: middle [x, y], along (unit vector), length, thickness.
    bodies: node of robot.glb that holds many -> {part: its box (m, home)}"""
    W = np.array([[0, 1.0, 0], [-1, 0, 0], [0, 0, 1]]); o = {}
    for n, x, y, q in B.at:
        i = I[n]; c = W @ [x, y, 0]
        if "R" not in i: o[n] = dict(parts=i["parts"], mid=c[:2].round(5).tolist(), along=(W @ spin(q) @ [1, 0, 0])[:2].round(3).tolist(), length=round(i["cable"], 5), od=i["od"]); continue
        R = W @ spin(q) @ i["R"]; o[n] = dict(parts=i["parts"], R=R.round(9).tolist(), p=(c - W @ spin(q) @ i["mid"]).round(7).tolist())
    many = {}
    for x in G.values():
        for n, t in x.items():
            node = n.split("#")[0] if "#" in n else J["parts"][n][0]
            if "#" in n or node.startswith("fasteners"): many.setdefault(node, {})[n] = [*t.min((0, 1)).round(5).tolist(), *t.max((0, 1)).round(5).tolist()]
    json.dump(dict(size=[round(B.h, 4), round(B.w, 4)], pieces=o, bodies=many), open(FILE, "w"), indent=0); return o


def check(o, G, J, near=.0015):
    """Every piece once; on the floor within 0.05 mm; centre of mass over what touches the floor; no two nearer than `near` (m); clear of the furniture. -> list of what is wrong"""
    import fcl
    bad, M, lo, hi = [], {}, {}, {}; count = [p for x in o.values() for p in x["parts"]]; want = [p for x in G.values() for p in x]; bad += [f"{p} is missing" for p in set(want) - set(count)] + [f"{p} lies there twice" for p in set(count) if count.count(p) > 1]
    for n, x in o.items():
        if "R" not in x: a = np.array(x["along"]) * x["length"] / 2; e = np.array([[*(np.array(x["mid"]) + k * a), x["od"] / 2] for k in np.linspace(-1, 1, 41)]); w = x["od"] / 2 * (1 - np.abs([*x["along"], 0])); lo[n], hi[n] = e.min(0) - w, e.max(0) + w; M[n] = (x, e); continue
        R, p = np.array(x["R"]), np.array(x["p"]); t = np.concatenate([G[n][k] for k in x["parts"]]); v = t.reshape(-1, 3) @ R.T + p; z = v[:, 2]; lo[n], hi[n] = v.min(0), v.max(0); c = centre(G[n], J) @ R.T + p; d = inside(polygon(v[z < z.min() + 5e-5][:, :2]), c[:2])
        if abs(z.min()) > 5e-5: bad.append(f"{n}: {1e3 * z.min():.2f} mm above the floor")
        if d < -2e-4: bad.append(f"{n} would tip over: its centre of mass is {-1e3 * d:.1f} mm beside its foot")
        m = fcl.BVHModel(); m.beginModel(len(t), 3 * len(t)); m.addSubModel(v, np.arange(3 * len(t)).reshape(-1, 3)); m.endModel(); M[n] = fcl.CollisionObject(m)
    N = list(M); A, C = np.array([lo[n] for n in N]), np.array([hi[n] for n in N]); least = (9, "", "")
    for i, n in enumerate(N):
        for j in np.flatnonzero((A[i] - .02 < C).all(1) & (C[i] + .02 > A).all(1)):
            if j <= i: continue
            m = N[j]
            if isinstance(M[n], tuple) or isinstance(M[m], tuple): d = float(np.linalg.norm(np.maximum(0, np.maximum(A[i] - C[j], A[j] - C[i]))))      # a straight cable: by its box
            else: d = fcl.distance(M[n], M[m], fcl.DistanceRequest(), fcl.DistanceResult())
            least = min(least, (d, n, m)); bad += [f"{n} and {m}: {1e3 * max(d, 0):.1f} mm apart"] if d < near else []
    print(f"nearest: {least[1]} and {least[2]}, {1e3 * least[0]:.1f} mm"); return bad


def main():
    import pickle
    if "check" in sys.argv: G, J = load(); o = json.load(open(FILE))["pieces"]
    else:
        C = os.path.join(FILM, "out", "items.pkl"); k = [FS.sha(os.path.join(FS.ROBOT, n)) for n in ("robot.glb", "parts.json", "sequence.json", "joined.json") if os.path.exists(os.path.join(FS.ROBOT, n))] + [FS.sha(os.path.abspath(__file__))]; have = pickle.load(open(C, "rb")) if os.path.exists(C) else (None, None)      # 1 minute saved when only a rule of the place changes
        if have[0] != k: have = k, items(); os.makedirs(os.path.dirname(C), exist_ok=True); pickle.dump(have, open(C, "wb"))
        I, G, J = have[1]; B, D = fit(I, J); print(f"{len(I)} pieces, {len(J['parts'])} parts, {B.w:.2f} x {B.h:.2f} m"); o = write(B, I, G, J)
        if "draw" in sys.argv: draw(B, I, G, J, os.path.join(FILM, "out", "robot_layout.png"))
    bad = check(o, G, J); print(*bad[:40], f"{len(bad)} faults", sep="\n"); RB.record("layout", dict(key=RB.key("layout"), faults=bad)); sys.exit(1 if bad else 0)


if __name__ == "__main__": FS.checked(main)
