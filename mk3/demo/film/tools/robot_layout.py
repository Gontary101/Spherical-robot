"""All parts of the robot laid out on the workshop floor (shots `parts` and `assembly`): which piece lies where, on which of its faces, and the proof that it can.

    ROBOT=<folder with robot.glb, robot.json, parts.json> python3 tools/robot_layout.py          -> robot_layout.json, out/robot_layout.png; 2 minutes, 1.5 GB; exit 1 if a rule is broken
    ... robot_layout.py check                                                                    only the proof, on the file that is there

Needs numpy, scipy, pillow. Nothing is placed by hand. The rules:
  piece     what is bought or made as one: a board with its posts, a cell with its ends (BOUGHT). Every screw, nut and insert is a piece.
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

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path.insert(0, FILM)
import apart  # noqa: E402
import filmspec as FS  # noqa: E402

FILE = os.path.join(FILM, "robot_layout.json")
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
            Q = [tri[k] for _, k in FS.pieces(tri)]; B = np.array([[*t.min((0, 1)), *t.max((0, 1))] for t in Q]); C = np.array([P[n][5] for n in L]); D = np.abs(B[:, None] - C[None]).max(2)
            if len(Q) != len(L): raise SystemExit(f"{node}: {len(Q)} bodies in the mesh, {len(L)} in parts.json")
            for i, j in zip(*assign(D)):
                if D[i, j] > 6e-4: raise SystemExit(f"{L[j]}: nearest body is {1e3 * D[i, j]:.2f} mm off")
                own[L[j]] = Q[i]; piece[L[j]] = L[j]
        elif re.fullmatch(r"(cells|cell_ends)_.", node):         # one body for each cell, two for its ends
            for i, (c, k) in enumerate(FS.pieces(tri)): own[f"{node}#{i}"] = tri[k]
        else: own[node] = tri; piece[node] = next((re.sub(p, r, node) for p, r in BOUGHT if re.fullmatch(p, node)), P[node][8] if P[node][8] in P else node)
    for s in "LR":
        c = [n for n in own if n.startswith(f"cells_{s}#")]; T = cKDTree([own[n].reshape(-1, 3).mean(0)[[0, 2]] for n in c])
        for n in c: piece[n] = n
        for n in own:
            if n.startswith(f"cell_ends_{s}#"): piece[n] = c[T.query(((own[n].min((0, 1)) + own[n].max((0, 1))) / 2)[[0, 2]])[1]]
    for n in piece:                                              # the piece of a piece
        while piece[piece[n]] != piece[n]: piece[n] = piece[piece[n]]
    out = {}
    for n in sorted(own): out.setdefault(piece[n], {})[n] = own[n]
    return out, J


def assign(D):
    from scipy.optimize import linear_sum_assignment
    return linear_sum_assignment(D)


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
    """[(tilt that tips it over (deg), height of the centre of mass, unit vector that points down)] for every side it can lie on."""
    H = ConvexHull(v); N, o = H.equations[:, :3], []
    for n, _ in {tuple(np.round(n, 3)): 1 for n in N}.items():
        n = N[np.abs(N - n).max(1).argmin()]; h = v[H.vertices] @ n; d = float(h.max() - com @ n); a = np.cross(n, [1, 0, 0] if abs(n[0]) < .7 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(n, a); w = v[H.vertices][h > h.max() - near]
        m = inside(polygon(np.stack([w @ a, w @ b], 1)), np.array([com @ a, com @ b])); o.append((float(np.degrees(np.arctan2(m, d))), d, n)) if m > -1e-6 else None
    return o


def frame(down, v, out):
    """Rotation (rows: picture's right, top, up) of a piece that lies on `down`: its smallest rectangle parallel to the picture, long side to the right."""
    up = -down; a = np.cross(up, [1, 0, 0] if abs(up[0]) < .7 else [0, 1, 0]); a /= np.linalg.norm(a); b = np.cross(up, a); q = np.stack([v @ a, v @ b], 1); h = polygon(q); best = None
    for e in np.roll(h, -1, 0) - h:
        l = np.linalg.norm(e)
        if l < 1e-9: continue
        c, s = e / l; r = q @ np.array([[c, -s], [s, c]]); w, t = np.ptp(r[:, 0]), np.ptp(r[:, 1])
        if best is None or w * t < best[0] * .9995: best = (w * t, c, s, w, t)
    _, c, s, w, t = best; R = np.stack([c * a + s * b, -s * a + c * b, up])
    if t > w * 1.002: R = np.stack([R[1], -R[0], R[2]])
    r = v @ R.T; m = r.mean(0) - (r.min(0) + r.max(0)) / 2       # the heavy end to the left and below: pieces of one kind lie the same way round
    return np.stack([-R[0], -R[1], R[2]]) if m[0] > 1e-4 or (abs(m[0]) <= 1e-4 and m[1] > 1e-4) else R


def lie(name, parts, J):
    """-> R (robot axes at home -> picture axes), contact and tilt of one piece"""
    v = np.unique(np.concatenate([t.reshape(-1, 3) for t in parts.values()]).round(6), axis=0); com = centre(parts, J); L = rests(v, com); q = J["parts"].get(name.split("#")[0]); out = com * [0, 1, 0] if abs(com[1]) > .03 else com
    if q and q[3] == "fastener": L = [min([x for x in L if x[0] > -.5], key=lambda x: (round(x[1], 5), -x[0]))]      # a screw lies on its side
    good = [x for x in L if x[0] > TIP] or [x for x in L if x[0] > .5] or L
    if not good: raise SystemExit(f"{name} cannot lie anywhere")
    low = min(x[1] for x in good); tip, h, down = max((x for x in good if x[1] < low + .001), key=lambda x: (round(float(-x[2] @ out), 3), x[0])); return frame(down, v, out), v, com, tip


# ------------------------------------------------------------------------------------------------- what lies where
S = lambda p: p + r"_{s}"                                        # {s}: L on the left, R on the right
SIDE = [                                                         # one wheel and what is fixed to its side of the body: width of the block (m), then its rows
    ("tread", .80, [r"side_pad\d_{s}", r"crown_pad\d_{s}", r"shell\d_{s}", r"web\d_{s}", r"stop_strip\d_{s}"]),
    ("wheel", .58, [r"edge_ring_{s}", r"star_{s}", r"disc_{s}", r"cap_{s}", r"white_ring\d_{s}", r"plug_{s}"]),
]
MIDDLE = []


def kinds(I, J):
    """Sets of like pieces, for looking at while writing BLOCKS."""
    D = {}
    for n, x in I.items():
        k = re.sub(r"\d+", "#", re.sub(r"_[LRF](?=\d|_|$)", "_*", n)); D.setdefault((k, tuple((x["size"] * 1e3).round().astype(int))), []).append(n)
    return D


def items():
    G, J = load(); o = {}
    for n, parts in G.items():
        if n in J["cables"]:
            p, od = J["cables"][n]; l = float(np.linalg.norm(np.diff(np.array(p), axis=0), axis=1).sum()); o[n] = dict(parts=list(parts), cable=l, od=od, size=np.array([l, od, od])); continue
        R, v, com, tip = lie(n, parts, J); r = v @ R.T; o[n] = dict(parts=list(parts), R=R, size=np.ptp(r, 0), at=(r.min(0) + r.max(0)) / 2 * [1, 1, 0] + [0, 0, r[:, 2].min()], tip=tip, com=com)
    return o, G, J


if __name__ == "__main__":
    I, G, J = items(); print(len(I), "pieces,", len(J["parts"]), "parts")
    for (k, s), L in sorted(kinds(I, J).items(), key=lambda x: -x[0][1][0] * x[0][1][1]): print(f"{len(L):4d}  {k:34s} {s}  tip {min(I[n].get('tip', 0) for n in L):.0f}  {L[0]}")
