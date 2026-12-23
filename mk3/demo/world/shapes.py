"""
Collision shapes from the visible meshes: every loose part gets its oriented box; parts are cut until the box stands off the
surface by less than the tolerance and glued back together where one box still fits. Round things become stacks of discs.
Reads out/units.npz (units.py), writes shapes.json: {kind: [[type, centre, size, quaternion or null, weight], ...]}.

    python3 shapes.py
"""
import json
import math
import os

import numpy as np
import trimesh
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
TOL = dict(table=0.006, chair=0.006)
STEEL = dict(chair=lambda e: e[0] > 0.0095 or e[0] < 0.0075, table=lambda e: not (0.017 < e[0] < 0.019))


THIN = dict(table=0.0265, chair=0.0125)


def solid(T, e, q, thin):
    """Reference surface of a part. Scans often lack undersides, so a part no thicker than `thin` counts as solid across its thickness."""
    k = int(np.argmin(e))
    if e[k] > thin:
        return q
    a = T[:3, k]
    t = (q - T[:3, 3]) @ a
    return np.vstack([q, q + np.outer(-e[k] / 2 - t, a), q + np.outer(e[k] / 2 - t, a)])


def slices(v, ax, cuts):
    """Axis-aligned boxes round everything between two cuts along an axis."""
    out = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        w = v[(v[:, ax] >= a - 1e-6) & (v[:, ax] <= b + 1e-6)]
        if len(w):
            lo, hi = w.min(0), w.max(0)
            lo[ax], hi[ax] = a, b
            out.append(["box", ((lo + hi) / 2).round(5).tolist(), ((hi - lo) / 2).round(5).tolist(), None, float(np.prod(hi - lo))])
    return out


def dense(m, d):
    v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, d, max_iter=12)
    return np.asarray(v), np.asarray(f)


def bar(e, tol):
    """A round bar fills its box except for the corners (0.41 r): do not chop it for that."""
    m = float(np.sort(e)[1])
    return max(tol, 0.25 * m) if m < 0.05 else tol


def thin_out(p, d=0.0045):
    """One point per cell; the extreme points of the cloud stay."""
    _, i = np.unique(np.floor(p / d).astype(np.int64), axis=0, return_index=True)
    return p[np.unique(np.concatenate([i, p.argmin(0), p.argmax(0)]))]


def obb(p):
    try:
        T, e = trimesh.bounds.oriented_bounds(p, ordered=False)
        T = np.linalg.inv(T)
    except Exception:                                       # flat or degenerate part
        c = (p.min(0) + p.max(0)) / 2
        T, e = np.eye(4), np.maximum(p.max(0) - p.min(0), 5e-4)
        T[:3, 3] = c
    if np.linalg.det(T[:3, :3]) < 0:
        T[:3, 0] *= -1
    # an axis-aligned box that is as good is preferred
    e2 = p.max(0) - p.min(0)
    if np.prod(np.maximum(e2, 1e-3)) < 1.02 * np.prod(np.maximum(e, 1e-3)):
        T = np.eye(4)
        T[:3, 3] = (p.min(0) + p.max(0)) / 2
        e = e2
    return T, np.maximum(e, 8e-4)


def excess(T, e, tree, d=0.008, where=False):
    q = []
    for ax in range(3):
        a, b = [k for k in range(3) if k != ax]
        na, nb = [max(2, min(40, int(e[k] / d) + 1)) for k in (a, b)]
        A, B = np.meshgrid(np.linspace(-0.5, 0.5, na) * e[a], np.linspace(-0.5, 0.5, nb) * e[b])
        for s in (-0.5, 0.5):
            P = np.zeros((A.size, 3))
            P[:, ax], P[:, a], P[:, b] = s * e[ax], A.ravel(), B.ravel()
            q.append(P)
    q = np.concatenate(q) @ T[:3, :3].T + T[:3, 3]
    r = tree.query(q)[0]
    return (float(r.max()), q[int(np.argmax(r))]) if where else float(r.max())


def fit(kind, v, f):
    tol = TOL[kind]
    m = trimesh.Trimesh(v, f, process=False)
    m.merge_vertices(merge_norm=True, merge_tex=True, digits_vertex=5)
    d = max(0.004, tol * 0.6)
    boxes, done = [], []
    todo = [(p.vertices, p.faces, 0) for p in m.split(only_watertight=False)]
    while todo:
        pv, pf, depth = todo.pop()
        dv, df = dense(trimesh.Trimesh(pv, pf, process=False), max(d, 0.006))
        T, e = obb(dv)
        ex, at = excess(T, e, cKDTree(solid(T, e, thin_out(dv), THIN.get(kind, 0))), where=True)
        ex -= d * 0.5
        if ex <= bar(e, tol) or depth > 6 or e.max() < 0.07:
            done.append((T, e, thin_out(dv)))
            continue
        ax = int(np.argmax(e))
        w = float((at - T[:3, 3]) @ T[:3, ax])                                # cut beside the place where the box stands off most
        w = float(np.clip(w - math.copysign(2.0 * ex, w), -0.40 * e[ax], 0.40 * e[ax]))
        t = (dv[df].mean(1) - T[:3, 3]) @ T[:3, ax] - w
        for s in (t < 0, t >= 0):
            if s.any():
                u, inv = np.unique(df[s], return_inverse=True)
                todo.append((dv[u], inv.reshape(-1, 3), depth + 1))
    done = [b for b in done if b[1].max() > 0.012]
    # glue neighbours while one box still fits both
    P = [b[2] for b in done]
    B = [(b[0], b[1]) for b in done]
    lo, hi = [p.min(0) for p in P], [p.max(0) for p in P]
    changed = True
    bad = set()
    while changed:
        changed = False
        order = sorted(((float(np.linalg.norm((lo[i] + hi[i] - lo[j] - hi[j]) / 2)), i, j) for i in range(len(P)) for j in range(i + 1, len(P))
                        if P[i] is not None and P[j] is not None and (np.maximum(lo[i], lo[j]) - np.minimum(hi[i], hi[j])).max() < 2 * tol and (i, j) not in bad))
        used = set()
        for _, i, j in order:
            if i in used or j in used or (i, j) in bad:
                continue
            q = np.vstack([P[i], P[j]])
            T, e = obb(q)
            if e.max() < 0.07 or excess(T, e, cKDTree(np.vstack([solid(*b, p, THIN.get(kind, 0)) for b, p in ((B[i], P[i]), (B[j], P[j]))]))) - d * 0.5 <= bar(e, tol):
                P.append(q)
                B.append((T, e))
                lo.append(q.min(0))
                hi.append(q.max(0))
                P[i] = P[j] = None
                used |= {i, j}
                changed = True
            else:
                bad.add((i, j))
    out = []
    for p, b in zip(P, B):
        if p is not None:
            T, e = b
            q = trimesh.transformations.quaternion_from_matrix(T)
            w = float(np.prod(e)) * (7800 if kind in STEEL and STEEL[kind](np.sort(e)) else 650)
            out.append(["box", T[:3, 3].round(5).tolist(), (e / 2).round(5).tolist(), [round(float(c), 6) for c in q], w])
    # proof: every vertex lies in a box (1 mm slack), worst stand-off of a box from the mesh
    X = np.vstack([p for p in P if p is not None])
    inside = np.zeros(len(X), bool)
    for t, c, h, q, _ in out:
        R = trimesh.transformations.quaternion_matrix(q)[:3, :3]
        inside |= (np.abs((X - c) @ R) <= np.array(h) + 1.5e-3).all(1)
    tree = cKDTree(X)
    tree = cKDTree(np.vstack([solid(*b, p, THIN.get(kind, 0)) for p, b in zip(P, B) if p is not None]))
    ex = max(excess(b[0], b[1], tree) for p, b in zip(P, B) if p is not None)
    print(f"{kind:12s} boxes {len(out):3d}  vertices outside {int((~inside).sum())}  largest stand-off {1e3 * ex:.1f} mm", flush=True)
    return out


def discs(kind, v, zs, inner=None):
    """Stack of discs between the heights zs, each as wide as the mesh there."""
    r = np.hypot(v[:, 0], v[:, 1])
    out = []
    for a, b in zip(zs[:-1], zs[1:]):
        m = (v[:, 2] >= a - 1e-4) & (v[:, 2] <= b + 1e-4)
        if m.any():
            R = float(r[m].max())
            out.append(["cyl", [0, 0, round((a + b) / 2, 5)], [round(R, 5), round((b - a) / 2, 5)], None, math.pi * R * R * (b - a) * 300])
    return out


def whole(v, w=1.0):
    """One box round all of it, along the axes."""
    lo, hi = v.min(0), v.max(0)
    return ["box", ((lo + hi) / 2).round(5).tolist(), ((hi - lo) / 2).round(5).tolist(), None, w]


def turned(v, w=1.0):
    """One box round all of it, turned about y (panels of an A-board)."""
    best = None
    for a in np.radians(np.arange(-35, 35.01, 0.25)):
        c, s = math.cos(a), math.sin(a)
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        q = v @ R
        lo, hi = q.min(0), q.max(0)
        vol = float(np.prod(hi - lo))
        if best is None or vol < best[0]:
            best = (vol, R @ ((lo + hi) / 2), (hi - lo) / 2, [math.cos(a / 2), 0.0, math.sin(a / 2), 0.0])
    return ["box", best[1].round(5).tolist(), best[2].round(5).tolist(), [round(c, 6) for c in best[3]], w]


def cells(v, f, cuts):
    """Bounding boxes of the surface inside each cell of a grid; an axis without cuts is not divided."""
    p, _ = dense(trimesh.Trimesh(v, f, process=False), 0.02)
    ix = [np.zeros(len(p), int) if c is None else np.clip(np.searchsorted(c, p[:, k], side="right") - 1, 0, len(c) - 2) for k, c in enumerate(cuts)]
    key = ix[0] * 10000 + ix[1] * 100 + ix[2]
    out = []
    for q in np.unique(key):
        w = p[key == q]
        lo, hi = w.min(0), w.max(0)
        i = (q // 10000, q // 100 % 100, q % 100)
        for k, c in enumerate(cuts):                        # neighbours touch
            if c is not None:
                if (ix[k] == i[k] - 1).any() and lo[k] - c[i[k]] < 0.022:
                    lo[k] = c[i[k]]
                if (ix[k] == i[k] + 1).any() and c[i[k] + 1] - hi[k] < 0.022:
                    hi[k] = c[i[k] + 1]
        if (hi - lo).max() > 0.004:
            out.append(["box", ((lo + hi) / 2).round(5).tolist(), (np.maximum(hi - lo, 0.002) / 2).round(5).tolist(), None, float(np.prod(np.maximum(hi - lo, 0.002)))])
    return out


def bars(P, r):
    """Round bars along a polyline."""
    out = []
    for p, q in zip(np.asarray(P[:-1], float), np.asarray(P[1:], float)):
        d = q - p
        n = float(np.linalg.norm(d))
        T = trimesh.geometry.align_vectors([0, 0, 1], d / n)
        out.append(["cyl", ((p + q) / 2).round(5).tolist(), [r, round(n / 2, 5)], [round(float(c), 6) for c in trimesh.transformations.quaternion_from_matrix(T)], n])
    return out


def part(v, f, keep):
    """Triangles whose corners all satisfy `keep`, and the others."""
    t = keep[f].all(1)
    out = []
    for g in (f[t], f[~t]):
        u, i = np.unique(g, return_inverse=True)
        out.append((v[u], i.reshape(-1, 3)))
    return out


def main():
    d = np.load(os.path.join(HERE, "out", "units.npz"))
    U = {k[:-2]: (d[k], d[k[:-2] + "|f"]) for k in d.files if k.endswith("|v")}
    S = {}
    top, under = part(*U["table"], U["table"][0][:, 2] > 0.7045)                                              # the boards of the top are one plate
    S["table"] = [whole(top[0], 9.0)] + fit("table", *under)
    S["chair"] = fit("chair", *U["chair"])
    v, f = U["bench"]
    S["bench"] = cells(v, f, (None, [-1.3, -1.035, -0.93, -0.66, 0.66, 0.93, 1.035, 1.3], np.linspace(0, v[:, 2].max(), 8)))
    P = {k: [c for c in trimesh.Trimesh(*U[k], process=True).split(only_watertight=False) if c.area > 0.1] for k in ("armchair", "coffeetable")}
    n = lambda a, b, d: np.linspace(a, b, max(2, int(math.ceil((b - a) / d)) + 1))                       # noqa: E731
    S["armchair"], S["coffeetable"] = [], []
    for c in P["armchair"]:                                 # side frames in small cells, cushions as leaning boxes
        lo, hi = c.bounds
        side = hi[1] - lo[1] < 0.12
        S["armchair"] += cells(np.asarray(c.vertices), np.asarray(c.faces), (n(lo[0], hi[0], 0.11), None, n(lo[2], hi[2], 0.11))) if side else [turned(np.asarray(c.vertices), 3.0)]
    for c in P["coffeetable"]:                              # top, feet and bars whole, trestles in cells
        lo, hi = c.bounds
        S["coffeetable"] += cells(np.asarray(c.vertices), np.asarray(c.faces), (n(lo[0], hi[0], 0.10), n(lo[1], hi[1], 0.13), n(lo[2], hi[2], 0.10))) if hi[2] - lo[2] > 0.1 else [whole(np.asarray(c.vertices))]
    a, r = np.linspace(0, math.pi / 2, 5), 0.10           # bicycle stand: the bent tube of units.stand()
    P = [(-0.35, 0, 0)] + [(-0.35 + r - r * math.cos(t), 0, 0.76 - r + r * math.sin(t)) for t in a] + [(0.35 - r + r * math.sin(t), 0, 0.76 - r + r * math.cos(t)) for t in a] + [(0.35, 0, 0)]
    S["stand"] = bars(P, 0.024)
    S["sign"] = [["cyl", [0, 0, 1.28], [0.0305, 1.28], None, 6.0], ["cyl", [0.0375, 0, 2.20], [0.302, 0.0040], [math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0], 2.0]]
    S["carton"], S["parcel"] = [whole(U["carton"][0])], [whole(U["parcel"][0])]
    v = U["wetsign"][0]
    S["wetsign"] = [turned(v[s * v[:, 0] > -0.002]) for s in (-1, 1)]
    T = [c for c in trimesh.Trimesh(*U["board"], process=True).split(only_watertight=False) if c.area > 0.1]                     # eight timbers and two boards
    pan = [c for c in T if len(c.faces) == 2]
    S["board"] = [turned(c.vertices, c.area) for c in T if len(c.faces) > 2]
    S["board"] += [turned(np.concatenate([c.vertices for c in pan if s * c.vertices[:, 0].mean() > 0]), 2.0) for s in (-1, 1)]
    v = U["crate"][0]
    lo, hi = v.min(0), v.max(0)
    t = 0.016                                               # crate: floor and four sides
    S["crate"] = [whole(np.array([lo, [hi[0], hi[1], lo[2] + t]]), 1.0)]
    for ax in (0, 1):
        for a in ((lo[ax], lo[ax] + t), (hi[ax] - t, hi[ax])):
            p, q = lo.copy(), hi.copy()
            p[ax], q[ax] = a
            S["crate"].append(whole(np.array([p, q]), 1.0))
    for k in ("cabinet1", "cabinet2"):
        v = U[k][0]
        S[k] = slices(v, 2, [0, 0.12, 0.16, 1.02, 1.05, 1.08, float(v[:, 2].max())])
    v, _ = U["car"]
    S["car"] = []
    for a, b in zip(np.linspace(v[:, 1].min(), v[:, 1].max(), 8)[:-1], np.linspace(v[:, 1].min(), v[:, 1].max(), 8)[1:]):       # under the cover: 12 slices by 5 layers
        w = v[(v[:, 1] >= a - 0.06) & (v[:, 1] <= b + 0.06)]
        for t in slices(w, 2, np.linspace(0.0, w[:, 2].max(), 5)):
            t[1][1], t[2][1] = round((a + b) / 2, 5), round((b - a) / 2, 5)
            S["car"].append(t)
    S["cone"] = [["box", [0, 0, 0.0145], [0.14, 0.14, 0.0145], None, 1.1]]
    z = np.linspace(0.041, 0.470, 11)                       # fillet, then discs whose lower rims lie on the visible surface
    R = lambda z: 0.105 + (0.028 - 0.105) * (z - 0.028) / (0.470 - 0.028) + 0.0008                        # noqa: E731
    S["cone"] += [["cyl", [0, 0, 0.035], [0.1125, 0.006], None, 0.07]]
    S["cone"] += [["cyl", [0, 0, round((a + b) / 2, 5)], [round(R(a), 5), round((b - a) / 2, 5)], None, 0.07] for a, b in zip(z[:-1], z[1:])]
    v, _ = U["ball"]
    c = (v.min(0) + v.max(0)) / 2
    S["ball"] = [["ball", c.round(5).tolist(), [round(float(np.percentile(np.linalg.norm(v - c, axis=1), 55)), 5)], None, 1.0]]
    v, _ = U["bin"]
    S["bin"] = discs("bin", v, [0, 0.055, 0.68, 0.826, 0.85, 0.875, 0.907])
    v, _ = U["lamp"]
    S["lamp"] = discs("lamp", v, [0, 0.12, 0.25, 0.4, 0.6, 0.8, 0.95, 1.1, 1.3, 2.6])
    w = v[v[:, 2] > 2.6]
    S["lamp"].append(["box", ((w.min(0) + w.max(0)) / 2).round(5).tolist(), ((w.max(0) - w.min(0)) / 2).round(5).tolist(), None, 1.0])
    for k, zp in (("tubplant", 0.53), ("tubplant_b", 0.34)):
        v, _ = U[k]
        S[k] = discs(k, v, np.linspace(0, zp, 9 if k == "tubplant" else 6))
        (pv, pf), _ = part(*U[k], U[k][0][:, 2] > zp)       # foliage: boxes where there are leaves, so that nothing drives through them
        S[k] += cells(pv, pf, [np.linspace(pv[:, i].min(), pv[:, i].max(), n) for i, n in enumerate((4, 4, 5))])
    v, _ = U["parasol"]
    S["parasol"] = [["box", [0, 0, 0.035], [0.30, 0.30, 0.035], None, 50.0]] + discs("parasol", v, [0.07, 0.08]) + [["cyl", [0, 0, 0.22], [0.0305, 0.145], None, 1.0], ["cyl", [0, 0, 1.13], [0.025, 0.77], None, 1.0]]
    S["parasol"] += [["box", [0, 0, 2.30], [1.365, 1.365, 0.40], None, 1.0]]                              # canopy: above every robot and person
    for k in ("bike", "bike_b"):
        v, f = U[k]
        S[k] = cells(v, f, (np.linspace(v[:, 0].min(), v[:, 0].max(), 9), None, np.linspace(0, v[:, 2].max(), 6)))
    for k, B in S.items():                                  # no corner may reach below the feet of the visible thing: shorten such boxes along their length
        zmin = float(U[k][0][:, 2].min())
        for b in B:
            if b[0] != "box" or b[3] is None:
                continue
            R = trimesh.transformations.quaternion_matrix(b[3])[:3, :3]
            h = np.array(b[2], float)
            low = b[1][2] - float(np.abs(R[2]) @ h)
            if low < zmin - 2e-4:
                j = int(np.argmax(np.abs(R[2]) * h))
                cut = (zmin - low) / abs(R[2, j])
                b[2][j] = float(h[j] - cut / 2)
                b[1] = (np.array(b[1]) + R[:, j] * np.sign(R[2, j]) * cut / 2).round(5).tolist()
    p = os.path.join(HERE, "shapes.json")
    with open(p + ".tmp", "w") as f:
        json.dump({"note": "written by shapes.py", **S}, f, separators=(",", ":"), default=lambda v: round(float(v), 5))
    os.replace(p + ".tmp", p)
    print({k: len(s) for k, s in S.items()})


if __name__ == "__main__":
    main()
