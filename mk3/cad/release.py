"""
Files for the workshop -> mk3/release/
    drawings.pdf               one A3 sheet per part that a workshop makes (turned, milled, waterjet, laser and bent), then the lists of printed parts and of parts cut from sheet or stock
    parts/<name>.step          every made part;  dxf/<name>.dxf  flat plates;  stl/<name>.stl  printed parts;  *_mirrored: the other hand, where it is not the same piece turned round
    gyra_mk3.step              whole robot, every part named and coloured
    parts_<module>.zip         the files of parts/, stl/ and dxf/;  gyra_mk3.zip  the whole robot;  contents.txt  their checksums;  README.md
The folders and gyra_mk3.step stay out of git (.gitignore), the rest goes in: whoever clones can order every part without running the CAD.

    python mk3/cad/release.py [--no-step] [--only part ...]        ends with an error if the files for git are together larger than 60 MB

The shape is in the STEP file. The sheet has what a STEP file cannot carry: material, fits, threads, countersinks, finish, quantity, and the sizes to check. Holes and steps are
read from the solid itself, threads and nuts from the joints, fits from the text of the part ("bearing seats 72 P7").
"""
import hashlib
import math
import re
import shutil
import sys
import textwrap
import zipfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface  # noqa: E402
from OCP.BRepTools import BRepTools  # noqa: E402
from OCP.GCPnts import GCPnts_QuasiUniformDeflection  # noqa: E402
from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane  # noqa: E402
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf  # noqa: E402
from OCP.HLRAlgo import HLRAlgo_Projector  # noqa: E402
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape  # noqa: E402
from OCP.TopAbs import TopAbs_EDGE  # noqa: E402
from OCP.TopExp import TopExp_Explorer  # noqa: E402
from OCP.TopoDS import TopoDS  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

from assemble import build, mass_props  # noqa: E402
from base import *  # noqa: E402
from stamp import commit  # noqa: E402
from tri import tri  # noqa: E402

REL = os.path.join(HERE, "..", "release")
PRINT = re.compile(r"MJF|[Mm]ulti jet fusion|SLS|FDM|^print\b")
CUT = re.compile(r"^(routed|hot-wire|dry 3 h|own board|cut 88)|copper|FR4|S235")     # flat or simple: the DXF or one line in the list says it all
SCALES = (5, 2, 1, 1 / 2, 1 / 2.5, 1 / 5, 1 / 10)
A3 = (420.0, 297.0)
LIMIT = 60                                                                         # MB in git
PEM = {3: 4.22, 4: 5.41, 5: 6.35}                                                  # hole for the press nut CLS, +0.08 / 0 (PEM bulletin CL); the CAD draws d + 1.5
LETTERS = "ABCDEFGHJKLMNPQRSTUVWXYZ"
arr = lambda v: np.array(v.toTuple() if hasattr(v, "toTuple") else (v.X(), v.Y(), v.Z()), float)
num = lambda x: f"{round(x, 2) + 0.0:.2f}".rstrip("0").rstrip(".")
off_axis = lambda p, o, d: np.linalg.norm(np.cross(p - o, d))
key = lambda d: tuple(np.round(d, 3) + 0.0)


# ---- which parts are the same piece

def cloud(s):
    q = [(*arr(f.Center()), f.Area()) for f in s.Faces()]
    q = np.array([x for x in q if x[3] > .5])
    return q[:, :3] - arr(s.Center()), q[:, 3]


def twin(A, B):
    """Is the solid B the solid A turned round ("same") or its mirror image ("mirrored")? Compares middles and areas of all faces; None: neither.
    -> (which, M) with B = A @ M about their middles; M is None for a turned piece"""
    (P, a), (Q, b) = A, B
    if len(P) != len(Q):
        return None
    da, db = np.linalg.norm(P, axis=1), np.linalg.norm(Q, axis=1)
    like = [np.flatnonzero((np.abs(db - d) < .03) & (np.abs(b - x) < .002 * x + .05)) for d, x in zip(da, a)]
    if min(map(len, like)) == 0:
        return None
    o = sorted(range(len(P)), key=lambda i: (len(like[i]), -da[i]))
    i = next((i for i in o if da[i] > 1), None)
    j = i if i is None else next((j for j in o if da[j] > 1 and np.linalg.norm(np.cross(P[i], P[j])) > .1 * da[i] * da[j]), None)
    if j is None:                                                   # nothing off the axis: a turned piece
        return "same", None

    def frame(u, v, s):
        n = np.cross(u, v)
        x, n = u / np.linalg.norm(u), n / np.linalg.norm(n)
        return np.array([x, np.cross(n, x), s * n])
    more = lambda V, area: np.c_[V, .01 * area]                    # rim and bore of a disc have the same middle: the area tells them apart
    tree = cKDTree(more(Q, b))
    for s in (1, -1):
        for p in like[i]:
            for q in like[j]:
                if abs(P[i] @ P[j] - Q[p] @ Q[q]) < .05 * da[i] and np.linalg.norm(np.cross(Q[p], Q[q])) > 1e-6:
                    M = frame(P[i], P[j], 1).T @ frame(Q[p], Q[q], s)
                    if tree.query(more(P @ M, a))[0].max() < .05:
                        return "same" if s > 0 else "mirrored", M
    return None


def pieces(parts):
    """-> [(name, [as drawn], [mirrored], do the parts have other names than this?)]"""
    G, N, out = [], {}, []
    one = lambda p: [p] if "set" not in p.spec else [Part(f"{p.name}{i}", q, p.body, p.render, p.rho, p.mass / p.spec["set"], p.kind, p.spec) for i, q in enumerate(p.shape.Solids())]     # drawn as one part, made one by one
    for p in (q for p in parts for q in one(p)):
        if p.kind == "custom":
            what, vol, c = (p.spec.get("material"), p.spec.get("process")), p.shape.Volume(), cloud(p.shape)
            for w, v, c0, same, other in G:
                t = twin(c0, c) if w == what and abs(v - vol) < 1e-3 * vol + 1 else None
                if t:
                    (same if t[0] == "same" else other).append(p)
                    break
            else:
                G.append((what, vol, c, [p], []))
    for *_, s, m in G:
        stems = {re.sub(r"\d*(_(L|R|F|FL|FR|RL|RR))?\d*$", "", p.name) for p in s + m}
        n = min(stems, key=len)
        out.append([n, s, m, len(stems) > 1])
        N.setdefault(n, []).append(out[-1])
    for q in N.values():
        for g in q if len(q) > 1 else ():
            g[0], g[3] = g[1][0].name, len(g[1]) > 1
    return sorted(out, key=lambda g: g[0])


def place(A, B):
    """Where the solid A must go to be B, exact to 2 um at the middle of every face, or None. Corners: most of them, the seams of round holes may lie elsewhere."""
    (P, a), (Q, b) = cA, cB = cloud(A), cloud(B)
    t = twin(cA, cB) or ("", None)
    if t[0] != "same" or t[1] is None:
        return None
    q = Q[cKDTree(np.c_[Q, .01 * b]).query(np.c_[P @ t[1], .01 * a])[1]]
    u, _, v = np.linalg.svd((P - P.mean(0)).T @ (q - q.mean(0)))
    M = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ v))]) @ v
    T = q.mean(0) + arr(B.Center()) - (P.mean(0) + arr(A.Center())) @ M
    V, W = (np.array([arr(v) for v in s.Vertices()]) for s in (A, B))
    if np.abs((P - P.mean(0)) @ M + q.mean(0) - q).max() > .002 or len(V) != len(W) or np.mean(cKDTree(W).query(V @ M + T)[0] < .002) < .6:
        return None
    g = gp_Trsf()
    g.SetValues(*np.c_[M.T, T].ravel())
    return cq.Location(g)


# ---- what is on the solid

def surfaces(s):
    """Cylinders that go all round and others: [(point, axis, radius, from, to, inside?, angle)]; cones: [(point, axis, r_max, middle)]; flat sides: {direction: [area, exact direction]}"""
    C, K, F = {}, [], {}
    for f in s.Faces():
        a = BRepAdaptor_Surface(f.wrapped)
        t = a.GetType()
        if t == GeomAbs_Plane:
            n = arr(a.Plane().Axis().Direction())
            n = n if key(n) > (0, 0, 0) else -n
            F.setdefault(key(n), [0.0, n])[0] += f.Area()
        if t not in (GeomAbs_Cylinder, GeomAbs_Cone):
            continue
        g = a.Cylinder() if t == GeomAbs_Cylinder else a.Cone()
        d, o = arr(g.Axis().Direction()), arr(g.Axis().Location())
        d = -d if key(d) < (0, 0, 0) else d
        o = o - d * (o @ d)
        rim = np.array([arr(p) for e in f.Edges() for p in e.positions([0, .5, 1])])
        b = rim @ d
        if t == GeomAbs_Cone:
            K.append((o, d, max(off_axis(p, o, d) for p in rim), (b.min() + b.max()) / 2))
            continue
        u0, u1, v0, v1 = BRepTools.UVBounds_s(f.wrapped)
        q = arr(a.Value((u0 + u1) / 2, (v0 + v1) / 2))
        inside = bool(arr(f.normalAt(cq.Vector(*q))) @ (q - o - d * (q @ d)) < 0)
        C.setdefault((key(d), tuple(o.round(2) + 0.0), round(g.Radius(), 3), inside), []).append((o, d, b.min(), b.max(), u1 - u0))
    full, arc = [], []
    for (_, _, r, i), q in C.items():
        q.sort(key=lambda x: x[2])
        run = [[q[0]]]
        for x in q[1:]:
            run[-1].append(x) if x[2] < max(y[3] for y in run[-1]) + .02 else run.append([x])
        for g in run:
            lo, hi = min(x[2] for x in g), max(x[3] for x in g)
            a = sum(x[4] * (x[3] - x[2]) for x in g) / max(hi - lo, 1e-9)
            (full if a > .85 * 2 * math.pi else arc).append((g[0][0], g[0][1], r, lo, hi, i, min(a, 2 * math.pi)))
    return full, arc, K, F


def tolerances(sp):
    """{(diameter, inside?): class} from the texts: capital letter = bore, small letter = shaft"""
    t = " ".join(str(sp.get(k, "")) for k in ("fit", "material", "process", "note"))
    return {(float(d), c[0].isupper()): c for d, c in re.findall(r"\b(\d+(?:\.\d+)?) ?([HJKNPRSfghjkmnprs][0-9]{1,2})\b", t)}


def dia(D, inside, tol):
    """Diameter with its fit; the CAD draws a fitted bore up to 0.05 wider than its nominal size"""
    q = next((k for k in tol if k[1] == inside and abs(k[0] - D) < .051), None)
    return f"{q[0]:g} {tol[q]}" if q else num(D)


def threads(joints):
    T = {}
    for j in joints:
        i, d = j.info, j.info["d"]
        for k, m in enumerate(i["members"]):
            e = i["end"] if k == len(i["members"]) - 1 else None
            deep = math.ceil(2 * i.get("engagement", 0) + kernel.PITCH.get(d, 1)) / 2           # the drill goes 2 pitches + 1 mm past the screw's end, the full thread half a pitch
            t = {"tap": f"M{d:g} " + ("through" if i.get("through_tapped") else f"with at least {deep:g} mm of full thread"), "insert": f"for heat-set insert M{d:g}, {kernel.INSERT.get(d, (0, 0))[1]} long",
                 "pem": f"for press nut PEM CLS-M{d:g}: make the hole {PEM.get(d, 0)} +0.08 / 0, not as wide as in the STEP file"}.get(e, "")
            n = np.array(i["n"], float)
            T.setdefault(m, []).append((np.array(i["seat"], float) + n * i.get("grip", 0), n, t, e == "pem"))
    return T


def holes(p, T, full, cones):
    """[(text, point, axis, what is on one side only, direction to that side, is there another one behind it?)] of one part; steps on one axis are one hole"""
    tol, G, out = tolerances(p.spec), {}, []
    for o, d, r, lo, hi, inside, _ in full:
        if inside:
            G.setdefault((key(d), tuple(o.round(1) + 0.0)), []).append((o, d, r, lo, hi))
    walls = []                                                      # holes on one axis in two walls are two holes
    for g in G.values():
        g.sort(key=lambda x: x[3])
        run = [[g[0]]]
        for x in g[1:]:
            end = max(y[4] for y in run[-1])                        # a countersink between them joins two diameters
            cone = any(abs(abs(q[1] @ x[1]) - 1) < 1e-3 and off_axis(q[0], x[0], x[1]) < .05 and end - .3 < q[3] < x[3] + .3 for q in cones)
            run[-1].append(x) if x[3] < end + (3.0 if cone else .6) else run.append([x])
        walls += [(sorted(q, key=lambda x: x[2]), len(run) > 1) for q in run]
    for g, more in walls:
        o, d, r, lo, hi = g[0]
        a, b = min(x[3] for x in g), max(x[4] for x in g)
        end = [p.shape.isInside(cq.Vector(*(o + d * t)), 1e-4) for t in (a - .3, b + .3)]
        blind = any(end)
        on = lambda q, e, tol_: abs(abs(e @ d) - 1) < 1e-3 and off_axis(q, o, d) < tol_
        _, n, th, nut = min((q for q in T.get(p.name, ()) if q[2] and on(q[0], q[1], .15) and a - 3 < q[0] @ d < b + 3), key=lambda q: abs(q[0] @ d - (a + b) / 2), default=(0, d, "", False))
        th = th or ("" if blind else p.spec.get("tap", {}).get(round(2 * r, 1), ""))
        step = [x for x in g[1:] if x[2] > r + .02]
        tx = f"{'drill ' if th.startswith('M') else ''}dia {num(2 * r) if nut else dia(2 * r, True, tol)}" + (f", {hi - lo:.1f} deep" if blind else " through")
        tx += "".join(f"; dia {dia(2 * r2, True, tol)} x {h2 - l2:.1f}" for _, _, r2, l2, h2 in step)
        c = max((q for q in cones if on(q[0], q[1], .05) and r + .3 < q[2] < 3 * r and r < 6 and a - 3 < q[3] < b + 3), key=lambda q: q[2], default=None)
        tx += f"; countersink dia {2 * c[2]:.1f} x 90 deg" if c else ""
        side = ("nut pressed in", n) if nut else ("countersink", d * np.sign(c[3] - (a + b) / 2)) if c else ("open", d * (end[0] - end[1])) if end[0] != end[1] else \
            ("wide", d * np.sign(sum(x[3] + x[4] for x in step) / len(step) - a - b)) if step else ("", 0 * d)
        out.append((tx + (f"; {th}" if th else ""), o + d * (a + b) / 2, d, *side, more))
    return out


# ---- sheet

def outline(shape, eye, up):
    """Visible and hidden lines of the solid seen from `eye`: 2-D polylines, x to the right, `up` upwards"""
    h = HLRBRep_Algo()
    h.Add(shape.wrapped)
    h.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*map(float, eye)), gp_Dir(*map(float, np.cross(up, eye))))))
    h.Update()
    h.Hide()
    t, out = HLRBRep_HLRToShape(h), {"seen": [], "hidden": []}
    for k, c in (("seen", t.VCompound()), ("seen", t.OutLineVCompound()), ("hidden", t.HCompound())):
        if c is None or c.IsNull():
            continue
        e = TopExp_Explorer(c, TopAbs_EDGE)
        while e.More():
            q = GCPnts_QuasiUniformDeflection(BRepAdaptor_Curve(TopoDS.Edge_s(e.Current())), .05)
            if q.IsDone() and q.NbPoints() > 1:
                out[k].append(np.array([(q.Value(i).X(), q.Value(i).Y()) for i in range(1, q.NbPoints() + 1)]))
            e.Next()
    return out


def frame(p, full, F):
    """Rows x', y', z' of the sheet: z' towards the reader of the main view. Turned parts lie with their axis to the right, others show their largest flat side."""
    A = {}
    for o, d, r, lo, hi, *_ in full:
        A.setdefault(key(d), [0.0, d])[0] += 2 * math.pi * r * (hi - lo)
    pick = lambda D, ex=(): max((v for v in D.values() if all(abs(v[1] @ e) < 1e-3 for e in ex)), key=lambda v: v[0], default=(0, None))[1]
    first = lambda *q: next(v for v in q if v is not None)
    any_ = lambda v: np.cross(v, np.eye(3)[np.argmin(np.abs(v))])
    turned = bool(re.search(r"turn|rod|to length|to 14.7", p.spec.get("process", "") + p.name) and A)
    if turned:
        x = pick(A)
        z = first(pick(A, [x]), pick(F, [x]), any_(x))
    else:
        z = first(pick(F), np.array([0.0, 1.0, 0.0]))
        x = first(pick(F, [z]), any_(z))
    x, z = (np.array(v, float) / np.linalg.norm(v) for v in (x, z))
    y = np.cross(z, x)
    V = np.array([arr(v) for v in p.shape.Vertices()])
    if not turned and np.ptp(V @ y) > np.ptp(V @ x):
        x, y = y, -x
    return np.array([x, y, z]), turned


def moved(s, R):
    return s.moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=tuple(R[0]), normal=tuple(R[2]))).inverse)


def paper():
    fig = plt.figure(figsize=(A3[0] / 25.4, A3[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, A3[0]), ylim=(0, A3[1]))
    ax.axis("off")
    return fig, ax


def measure(ax, a, b, v):
    ax.annotate("", a, b, arrowprops=dict(arrowstyle="<->", lw=.4, shrinkA=0, shrinkB=0, mutation_scale=5))
    r = a[0] == b[0]
    ax.text((a[0] + b[0]) / 2 - (1.2 if r else 0), (a[1] + b[1]) / 2 - (0 if r else 1.2), f"{v:.1f}", fontsize=6.5, rotation=90 if r else 0, ha="right" if r else "center", va="center" if r else "top")


def title(ax, name, p, n, m, k, size):
    ax.add_patch(plt.Rectangle((10, 8), 400, 281, fill=False, lw=.9))
    ax.add_patch(plt.Rectangle((270, 8), 140, 40, fill=False, lw=.9))
    ax.text(274, 41, name, fontsize=13, weight="bold")
    for y, s, t in ((35, 7.5, f"Per robot: {f'{n} pieces' if n > 1 else '1 piece'} as drawn" + (f" + {m} mirrored ({name}_mirrored.step)" if m else "")),
                    (30, 7.5, f"{size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, {1000 * mass_props(p)['mass']:.0f} g"),
                    (25, 7.5, f"Scale {f'{k:g} : 1' if k >= 1 else f'1 : {1 / k:g}'} on A3, first-angle projection, mm"),
                    (20, 6.5, f"Shape: parts/{name}.step. Sizes without a tolerance: ISO 2768-mK. Edges broken 0.3. Ra 3.2, fits 1.6."), (11, 6.5, f"GYRA Mk3, drawn from the CAD, state {commit()}")):
        ax.text(274, y, t, fontsize=s)


def hole_rows(H, zero):
    """Texts of the hole table and {view: [(label, point)]}"""
    G, rows, tag = {}, [], {}
    IJ = ((0, 1), (2, 1), (0, 2), None)
    for tx, q, a, what, to, more in H:
        s = next((w for w, e in (("front", (0, 0, 1)), ("back", (0, 0, -1)), ("left", (-1, 0, 0)), ("right", (1, 0, 0)), ("top", (0, 1, 0)), ("bottom", (0, -1, 0))) if to @ e > .999), None)
        tx += (f"; {what} on the {s}" if s else "") + (f"; in the wall at {num(abs(a @ (q - zero)))} from the zero point" if more else "")
        v = 0 if abs(a[2]) > .999 else 1 if abs(a[0]) > .999 else 2 if abs(a[1]) > .999 else 3
        G.setdefault((v, tx), []).append(q)
    for i, ((v, tx), q) in enumerate(sorted(G.items(), key=lambda x: x[0])):
        L, ij = LETTERS[i % 24] * (1 + i // 24), IJ[v]
        q = sorted(q, key=lambda c: (round(c[1], 1), c[0]))
        r = [c - zero for c in q]
        rr = [math.hypot(c[ij[0]], c[ij[1]]) for c in r] if ij else [0]
        rows.append(("b", f"{L}  {len(q)} x {tx}"))
        if ij and len(q) > 2 and max(rr) - min(rr) < .05 and min(rr) > 1:
            an = sorted(round(math.degrees(math.atan2(c[ij[1]], c[ij[0]])) % 360, 1) for c in r)
            rows.append(("", f"on a circle of {2 * rr[0]:.2f} about the zero point, at " + ", ".join(f"{a:g}" for a in an) + " deg"))
        elif ij and len(q) == 1 and rr[0] < .02:
            rows.append(("", "on the zero axis"))
        elif ij:
            rows.append(("", ";  ".join(f"{L}{c + 1 if len(r) > 1 else ''} {x[ij[0]]:.2f}, {x[ij[1]]:.2f}" for c, x in enumerate(r))))
        else:
            rows.append(("", ";  ".join(f"{L}{c + 1 if len(r) > 1 else ''} {x[0]:.2f}, {x[1]:.2f}, {x[2]:.2f}" for c, x in enumerate(r)) + " (right, up, to the front); slanted, direction in the STEP file"))
        tag.setdefault(v, []).extend((L + (str(c + 1) if len(q) > 1 else ""), x) for c, x in enumerate(q))
    return rows, tag


def sheet(pdf, name, p, n, m, T):
    full, arc, cones, F = surfaces(p.shape)
    R, turned = frame(p, full, F)
    s = moved(p.shape, R)
    b = s.BoundingBox()
    lo, hi = np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
    w, h, d = size = hi - lo
    # zero point: axis and left end of a turned part; else the largest bore towards the reader; else the lower left corner at the back
    lie = lambda x, i: abs((R @ x[1])[i]) > .999
    big = max((x for x in full if x[5] and lie(x, 2) and 2 * x[2] > max(9.0, .1 * min(w, h))), key=lambda x: x[2], default=None)
    if turned:
        c = R @ max((x for x in full if lie(x, 0)), key=lambda x: x[2])[0]
        zero, where = np.array([lo[0], c[1], c[2]]), "axis of the part, left end"
    elif big:
        c = R @ big[0]
        zero, where = np.array([c[0], c[1], lo[2]]), f"middle of the bore of {2 * big[2]:g}, back"
    else:
        zero, where = lo.copy(), "lower left corner, back"
    rows, tag = hole_rows([(t, R @ q, R @ e, w_, R @ e2, more and not (turned and abs((R @ e)[0]) > .999)) for t, q, e, w_, e2, more in holes(p, T, full, cones)], zero)

    if turned:
        tol, st = tolerances(p.spec), []
        for x in full:
            if lie(x, 0) and np.linalg.norm((R @ x[0] - zero)[1:]) < .05:
                a = sorted((R[0] @ x[1]) * t - lo[0] for t in x[3:5])
                st.append((x[5], a[0], a[1], 2 * x[2]))
        steps = [("b", "Steps on the axis, distance from the left end")]
        for i, t in ((False, "outside"), (True, "inside")):
            q = [f"dia {dia(D, i, tol)} from {num(a0)} to {num(a1)}" for j, a0, a1, D in sorted(st) if j == i]
            steps += [("", t + ": " + ";  ".join(q))] if q else []
        skip = {q for q, (_, t) in enumerate(rows) if t == "on the zero axis" and "M" not in rows[q - 1][1]}      # already in the steps
        rows = steps + [x for q, x in enumerate(rows) if q not in skip and q + 1 not in skip]
    if "bend" in p.spec.get("process", ""):
        B = {}
        for o, e, r, a0, a1, i, a in arc:
            if i and a1 - a0 > 8 and any(not x[5] and .9 < x[2] - r < 6 and abs(x[6] - a) < .05 and abs(abs(x[1] @ e) - 1) < 1e-3 and off_axis(x[0], o, e) < .05 for x in arc):
                B[(round(math.degrees(a)), round(r, 1))] = B.get((round(math.degrees(a)), round(r, 1)), 0) + 1
        rows = [("b", "Bends"), ("", ";  ".join(f"{c} x {a} deg, inside radius {r:g}" for (a, r), c in sorted(B.items())) + (". " if B else "Drawn sharp: bend with an inside radius of the sheet's thickness, or the workshop's smallest one above that; the outside sizes count. ") +
                                 "Flat pattern: from the STEP file with the k-factor of the workshop.")] + rows

    k = next((q for q in SCALES if (w + d) * q < 214 and (h + d) * q < 222), SCALES[-1])
    fig, ax = paper()
    x0, y0 = 26.0, 281 - h * k - 12
    # first-angle projection: seen from the left -> drawn on the right, seen from above -> drawn below
    V = (("MAIN VIEW", (0, 0, 1), (0, 1, 0), (x0, y0), (lo[0], lo[1]), (w, h), lambda q: q[:2]), ("FROM THE LEFT", (-1, 0, 0), (0, 1, 0), (x0 + w * k + 24, y0), (lo[2], lo[1]), (d, h), lambda q: q[[2, 1]]),
         ("FROM ABOVE", (0, 1, 0), (0, 0, -1), (x0, y0 - 22 - d * k), (lo[0], -hi[2]), (w, d), lambda q: q[[0, 2]] * (1, -1)))
    for i, (t, eye, up, at, c0, sz, flat_) in enumerate(V):
        put = lambda q: (np.asarray(q) - c0) * k + at
        E = outline(s, eye, up)
        for q in E["hidden"]:
            ax.plot(*put(q).T, color="#8a93a5", lw=.3, ls=(0, (4, 3)))
        for q in E["seen"]:
            ax.plot(*put(q).T, color="black", lw=.6, solid_capstyle="round")
        for L, q in tag.get(i, ()):
            x = put(flat_(q))
            ax.plot(*x, "+", color="#b3261e", ms=3.5, mew=.4)
            ax.text(x[0] + .9, x[1] + .9, L, fontsize=4.6, color="#b3261e")
        ax.text(at[0], at[1] + sz[1] * k + 3, t, fontsize=6, color="#444")
        measure(ax, (at[0], at[1] - 4), (at[0] + sz[0] * k, at[1] - 4), sz[0])
        if i == 0:
            measure(ax, (at[0] - 4, at[1]), (at[0] - 4, at[1] + h * k), h)
            z = put(zero[:2])
            ax.plot([z[0] - 3, z[0] + 6], [z[1]] * 2, color="#1a56b0", lw=.6)
            ax.plot([z[0]] * 2, [z[1] - 3, z[1] + 6], color="#1a56b0", lw=.6)
            ax.text(z[0] + 6.5, z[1] - 1, "0", fontsize=6, color="#1a56b0")
    iso = outline(s, (1, 1, 1.2), (-1, 1.2, -1))["seen"]
    q = np.concatenate(iso)
    c0, c1 = q.min(0), q.max(0)
    x1, y1 = x0 + w * k + 24, y0 - 12                               # room below the side view, right of the view from above
    f = min((266 - x1) / (c1 - c0)[0], (y1 - 12) / (c1 - c0)[1], k)
    if f > .2 * k:
        for q in iso:
            ax.plot(*((q - c0) * f + (x1, 12)).T, color="black", lw=.4)

    sp = p.spec
    rows = [("b", "Material, process, finish")] + [("", t) for t in (sp.get("material", ""), sp.get("process", ""), "finish: " + sp.get("finish", "none"))] + \
           [("", f"{t}: {sp[q]}") for q, t in (("fit", "fits"), ("note", "note"), ("qty_note", "note")) if sp.get(q)] + \
           ([("", "Cut fitted and threaded holes smaller, then ream or drill.")] if re.search("waterjet|laser", sp.get("process", "")) else []) + \
           [("b", f"Zero point: {where}. Holes: right, up; from the left: to the front, up; from above: right, to the front")] + rows
    y = 283.0
    for bold, t in rows:
        for i, ln in enumerate(textwrap.wrap(t, 100, subsequent_indent="   ")):
            y -= 3.1 + (1.5 if bold and i == 0 else 0)
            if y < 54:
                ax.text(274, 50, "continued on the next sheet", fontsize=6, style="italic")
                title(ax, name, p, n, m, k, size)
                pdf.savefig(fig)
                plt.close(fig)
                fig, ax = paper()
                y = 280.0
            ax.text(274, y, ln, fontsize=5.8, weight="bold" if bold else "normal")
    title(ax, name, p, n, m, k, size)
    pdf.savefig(fig)
    plt.close(fig)


def table(pdf, head, cols, rows, width):
    X, fig, y = np.cumsum([14] + [w * 1.17 for w in width]), None, 0.0
    for r in rows:
        c = [textwrap.wrap(str(v), w) or [""] for v, w in zip(r, width)]
        h = 2.9 * max(map(len, c)) + 1.6
        if fig is None or y - h < 12:
            if fig:
                pdf.savefig(fig)
                plt.close(fig)
            fig, ax = paper()
            ax.text(14, 282, head, fontsize=11, weight="bold")
            ax.text(406, 288, f"GYRA Mk3, state {commit()}", fontsize=6, ha="right")
            for x, t in zip(X, cols):
                ax.text(x, 274, t, fontsize=6.5, weight="bold")
            y = 272.0
        ax.plot([14, 406], [y, y], color="#bbb", lw=.4)
        for x, q in zip(X, c):
            for i, ln in enumerate(q):
                ax.text(x, y - 3.1 - 2.9 * i, ln, fontsize=5.8)
        y -= h
    if fig:
        pdf.savefig(fig)
        plt.close(fig)


def flat(p, R):
    """Contour of a flat plate at half its thickness; None if the part is not flat"""
    s = moved(p.shape, R)
    b = s.BoundingBox()
    if b.zlen > 6.5:
        return None
    cut = s.intersect(cq.Workplane("XY", origin=((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2)).rect(2000, 2000).extrude(.02).val())
    f = [q for q in cut.Faces() if q.geomType() == "PLANE" and q.normalAt().z < -.999]
    return f if abs(sum(q.Area() for q in f) * b.zlen - p.shape.Volume()) < .06 * p.shape.Volume() else None


def stl(path, shape):
    """Triangles at most 0.03 mm off the solid. Every edge must have its two triangles, and the volume may differ by no more than that distance explains:
    the surface of a triangulated curve lies two thirds of its largest error off on average."""
    V, F = tri(shape, .03)
    E = np.concatenate([F[:, (0, 1)], F[:, (1, 2)], F[:, (2, 0)]]) @ np.array([len(V), 1])
    assert np.array_equal(np.sort(E), np.sort(E % len(V) * len(V) + E // len(V))), f"{path}: the mesh is not closed"
    t = V[F]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    vol = np.einsum("ij,ij->", t[:, 0], np.cross(t[:, 1], t[:, 2])) / 6
    assert abs(vol - shape.Volume()) < .02 * shape.Area(), f"{path}: the mesh has {vol / shape.Volume() - 1:.2%} more volume than the solid"
    D = np.zeros(len(F), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    D["n"], D["v"] = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12), t
    with open(path, "wb") as f:
        f.write(b"GYRA Mk3".ljust(80) + np.uint32(len(F)).tobytes() + D.tobytes())


def dxf(path, faces, nuts):
    """nuts: [(middle, thread)] of the holes for press nuts"""
    import ezdxf
    d = ezdxf.new("R2010")
    d.header["$INSUNITS"] = 4
    for w in (w for f in faces for w in (f.outerWire(), *f.innerWires())):
        E = w.Edges()
        if len(E) == 1 and E[0].geomType() == "CIRCLE":
            c = np.array(E[0].arcCenter().toTuple()[:2])
            m = next((m for q, m in nuts if np.linalg.norm(q[:2] - c) < .2), None)
            d.modelspace().add_circle(tuple(c), PEM[m] / 2 if m else E[0].radius())
            continue
        Q = [np.array([v.toTuple()[:2] for v in e.positions([0, 1] if e.geomType() == "LINE" else [i / 24 for i in range(25)])]) for e in E]
        P = list(Q.pop(0))
        while Q:                                                    # one closed line per contour
            i, q = min(((i, q) for i, a in enumerate(Q) for q in (a, a[::-1])), key=lambda x: np.linalg.norm(x[1][0] - P[-1]))
            assert np.linalg.norm(q[0] - P[-1]) < 1e-3, "contour is not closed"
            P += list(q[1:])
            Q.pop(i)
        d.modelspace().add_lwpolyline(P[:-1], close=True)
    d.saveas(path)


def undate(f):
    """The date in a STEP file would give a new checksum to a part that is the same as before."""
    with open(f, "r+b") as h:
        m = re.search(rb"'\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d", h.read(2000))
        if m:
            h.seek(m.start() + 1)
            h.write(b"2000-01-01T00:00:00")


def whole(parts, f):
    """The robot in one STEP file. A shape that occurs more than once is written once and placed: with a copy for each part it had 437 MB."""
    from mesh import LOOK
    asm, G, n = cq.Assembly(name="GYRA_Mk3"), {}, 0
    for p in parts:
        c = LOOK.get(p.render, ((.6, .6, .6, 1),))[0]
        v, at = p.shape.Volume(), None
        for s, w in G.setdefault((p.render, len(p.shape.Faces())), []):
            at = place(s, p.shape) if abs(v - w) < 1e-4 * v + .01 else None
            if at:
                break
        else:
            s, n = p.shape, n + 1
            G[p.render, len(s.Faces())].append((s, v))
        asm.add(s, loc=at or cq.Location(), name=p.name, color=cq.Color(*c[:3], max(c[3], .3)))
    asm.export(f, "STEP", write_pcurves=False)
    undate(f)
    print(f"{os.path.basename(f)}: {len(parts)} parts, {n} shapes, {os.path.getsize(f) / 1e6:.0f} MB", flush=True)


def pack(P):
    """Zips, their checksums and the README -> bytes that go into git, bytes of the largest file"""
    of = {t: a[0].spec.get("sub", "robot") for name, a, *_ in P for t in (name, name + "_mirrored")}
    Z = {}
    for d in ("parts", "stl", "dxf"):
        for f in sorted(os.listdir(os.path.join(REL, d))):
            Z.setdefault(f"parts_{of[os.path.splitext(f)[0]]}.zip", []).append(f"{d}/{f}")
    if os.path.exists(os.path.join(REL, "gyra_mk3.step")) and os.path.getsize(os.path.join(REL, "gyra_mk3.step")) < 1e8:
        Z["gyra_mk3.zip"] = ["gyra_mk3.step"]
    for f in os.listdir(REL):
        if f.endswith(".zip"):
            os.remove(os.path.join(REL, f))
    sha = lambda f: hashlib.sha256(open(os.path.join(REL, f), "rb").read()).hexdigest()
    for z, F in Z.items():
        with zipfile.ZipFile(os.path.join(REL, z), "w", zipfile.ZIP_DEFLATED, compresslevel=9) as h:
            for f in F:
                h.writestr(zipfile.ZipInfo(f, (2000, 1, 1, 0, 0, 0)), open(os.path.join(REL, f), "rb").read(), zipfile.ZIP_DEFLATED)      # the same bytes for the same parts
    open(os.path.join(REL, "contents.txt"), "w").write("".join(f"{sha(f)}  {f}\n" for f in [*Z, *(f for F in Z.values() for f in F)]))
    size = {z: os.path.getsize(os.path.join(REL, z)) for z in ["drawings.pdf", *Z]}
    what = {"drawings.pdf": "one A3 sheet per part that a workshop makes; at the end the printed parts and the parts cut from sheet or stock, with material, process and quantity",
            "gyra_mk3.zip": "the whole robot as one STEP file, every part named"}
    open(os.path.join(REL, "README.md"), "w").write("\n".join([
        "# Files to order and build the robot", "", f"Made by `mk3/cad/release.py` from the CAD of commit {commit()}. Nothing here needs the CAD program.", "", "| file | MB | what |", "|---|---|---|",
        *(f"| `{z}` | {b / 1e6:.1f} | {what.get(z) or f'{len(Z[z])} files of the ' + z[6:-4] + ': `parts/` STEP of every made part, `stl/` printed parts, `dxf/` flat plates; `_mirrored` is the other hand'} |" for z, b in size.items()),
        "| `contents.txt` | | checksums: unzip everything here, then `sha256sum -c contents.txt` |", "",
        "1. What to buy: `mk3/out/bom.md` (table: `bom.csv`), with supplier, order number and price.",
        "2. What to have made: `drawings.pdf` together with the STEP or DXF file of the same name. The STEP file is the shape, the sheet has threads, fits, material and finish.",
        "3. What to print: `mk3/cad/PRINTING.md`. **First the test pieces it names,** then the wheels.",
        "4. How it goes together: `mk3/out/build_guide.pdf`; its last pages list the cables.", ""]))
    return sum(size.values()) + sum(os.path.getsize(os.path.join(REL, f)) for f in ("contents.txt", "README.md")), max(size.values())


def main():
    only = sys.argv[sys.argv.index("--only") + 1:] if "--only" in sys.argv else None
    parts, joints, _ = build(verbose=False)
    T, P = threads(joints), pieces(parts)
    for d in ("parts", "stl", "dxf"):
        if not only:
            shutil.rmtree(os.path.join(REL, d), ignore_errors=True)
        os.makedirs(os.path.join(REL, d), exist_ok=True)
    n, printed, cut = dict(sheet=0, STEP=0, DXF=0, STL=0), [], []
    with PdfPages(os.path.join(REL, "drawings.pdf" if not only else "some.pdf")) as pdf:
        for name, a, m, other in P:
            if only and name not in only:
                continue
            p, pr = a[0], a[0].spec.get("process", "")
            hand = [(name, p)] + ([(name + "_mirrored", m[0])] if m else [])
            for t, q in hand:
                f = os.path.join(REL, "parts", t + ".step")
                q.shape.exportStep(f, write_pcurves=False)          # half the size; every program works them out again
                undate(f)
                n["STEP"] += 1
            full, _, cones, F = surfaces(p.shape)
            R, _ = frame(p, full, F)
            b = moved(p.shape, R).BoundingBox()
            note = "; ".join(str(p.spec[q]) for q in ("fit", "note", "qty_note") if p.spec.get(q))
            row = [name + (": " + ", ".join(q.name for q in a) if other else ""), f"{len(a)}" + (f" + {len(m)} mirrored" if m else ""), p.spec.get("material", ""), pr, p.spec.get("finish", ""), f"{b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}", f"{1000 * mass_props(p)['mass']:.1f}"]
            if PRINT.search(pr):
                for t, q in hand:
                    stl(os.path.join(REL, "stl", t + ".stl"), q.shape)
                    n["STL"] += 1
                c = {}
                for t, *_ in holes(p, T, full, cones):
                    if "insert" in t:
                        c[t] = c.get(t, 0) + 1
                printed.append(row + ["; ".join([f"{v} x {t} (dia +0.1 / 0)" for t, v in sorted(c.items())] + ([note] if note else []))])
                continue
            f = flat(p, R) if re.search(r"laser|waterjet|routed", pr) and "bend" not in pr and len(F) < 400 else None
            if f:
                dxf(os.path.join(REL, "dxf", name + ".dxf"), f, [(R @ np.array(j.info["seat"]), j.info["d"]) for j in joints if j.info["end"] == "pem" and j.info["members"][-1] == p.name])
                n["DXF"] += 1
            if CUT.search(pr + " " + p.spec.get("material", "")):
                cut.append(row + [("DXF. " if f else "") + note])
                continue
            sheet(pdf, name, p, len(a), len(m), T)
            n["sheet"] += 1
        cols, width = ["part", "pieces", "material", "process", "finish", "size mm", "g", "what to hold and check"], [22, 13, 44, 84, 24, 16, 7, 122]
        if printed:
            table(pdf, "Printed parts: STL and STEP files. If nothing else is said: 0.3 mm on 100 mm, holes as drawn", cols, printed, width)
        if cut:
            table(pdf, "Parts cut from sheet, rod or foam, and the circuit board", cols, cut, width)
    if "--no-step" not in sys.argv and not only:
        whole(parts, os.path.join(REL, "gyra_mk3.step"))
    size, big = (0, 0) if only else pack(P)
    print(f"{sum(len(a) + len(m) for _, a, m, _ in P)} made pieces, {len(P)} different: {n['sheet']} with a drawing for the workshop, {len(printed)} printed, {len(cut)} cut; "
          f"{n['STEP']} STEP, {n['DXF']} DXF, {n['STL']} STL" + (f"; {size / 1e6:.1f} MB for git, {LIMIT} allowed, largest file {big / 1e6:.1f}" if size else ""))
    return size > LIMIT * 1e6


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
