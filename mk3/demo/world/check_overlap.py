"""
Proof on the visible meshes (out/visible.npz): no two objects of the picture run into each other, nothing hovers, and the collision shapes of
campus.py coincide with what the camera sees.

    python3 check_overlap.py [out/visible.npz]        exit code 1 if anything fails

1 overlap    every pair of objects whose boxes touch goes through triangle against triangle tests (fcl). Allowed are only roots and stems in
             soil and the fixtures in EMBEDDED, which are built in on purpose.
2 support    every object that is not part of the ground must touch another one: gap below 1 mm.
3 physics    points on the visible surfaces near the route against the union of the collision shapes: how far the visible solid sticks out
             of them, and how far the collision surface lies in front of the visible one.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]
import fcl  # noqa: E402
import layout as L  # noqa: E402

EMBEDDED = [("tree", "planter"), ("plant", "planter"), ("plant", "tree"), ("plant", "plant"), ("weed", "*"), ("tree*_leaves", "tree")]
GROUNDLIKE = ("street", "manhole", "gutter", "gully", "kerb", "setts", "pavement", "square", "stairs", "ramp", "drain", "terrace", "south_wall", "stair_cheek", "house", "main_building", "lobby", "park_wall")


def match(n, p):
    if p == "*":
        return True
    if "*" in p:
        a, b = p.split("*")
        return n.startswith(a) and n.endswith(b)
    return n.startswith(p) and (len(n) == len(p) or not n[len(p)].isalpha()) and not n.endswith("_leaves")


def allowed(a, b):
    return any((match(a, p) and match(b, q)) or (match(b, p) and match(a, q)) for p, q in EMBEDDED)


def load(path):
    d = np.load(path)
    return [str(n) for n in d["names"]], {str(n): (d[f"{n}|v"].astype(float), d[f"{n}|f"]) for n in d["names"]}, [str(n) for n in d["dyn"]], [str(n) for n in d["soft"]]


def model(v, f):
    m = fcl.BVHModel()
    m.beginModel(len(v), len(f))
    m.addSubModel(v, f)
    m.endModel()
    return m


class World:
    def __init__(self, M):
        self.M = M
        self.box = {n: (v.min(0), v.max(0)) for n, (v, _) in M.items() if len(v)}
        self.b = {n: fcl.CollisionObject(model(*M[n]), fcl.Transform()) for n in self.box}

    def near(self, n, m=0.0):
        a, b = self.box[n]
        return [k for k, (c, d) in self.box.items() if k != n and (a - m <= d).all() and (c <= b + m).all()]

    def hit(self, a, b, shift=None):
        """Intersecting triangles of two objects: number and the points."""
        o = self.b[a]
        if shift is not None:
            o = fcl.CollisionObject(o.collision_geometry if hasattr(o, "collision_geometry") else model(*self.M[a]), fcl.Transform(np.asarray(shift, float)))
        q, r = fcl.CollisionRequest(num_max_contacts=400, enable_contact=True), fcl.CollisionResult()
        k = fcl.collide(o, self.b[b], q, r)
        return k, np.array([c.pos for c in r.contacts]) if k else np.zeros((0, 3))

    def gap(self, a, b):
        r = fcl.DistanceResult()
        return float(fcl.distance(self.b[a], self.b[b], fcl.DistanceRequest(), r))


def overlaps(W, names):
    bad, seen, ok = [], 0, 0
    for i, a in enumerate(names):
        for b in W.near(a):
            if b <= a:
                continue
            seen += 1
            k, p = W.hit(a, b)
            if not k:
                continue
            if allowed(a, b):
                ok += 1
                continue
            e = p.max(0) - p.min(0)
            bad.append((a, b, k, p.mean(0).round(3).tolist(), (1e3 * e).round(1).tolist()))
    return bad, seen, ok


def support(W, names, soft):
    out = []
    for n in names:
        if n.startswith(GROUNDLIKE) or n in soft:
            continue
        g = min([W.gap(n, k) for k in W.near(n, 0.05) if k not in soft or n.startswith(("plant", "tree"))] or [9.0])
        out.append((g, n))
    return sorted(out, reverse=True)


def physics(M, soft):
    """Signed distance of visible points to the union of the collision shapes (positive: the visible point sticks out)."""
    import campus as C
    G = [g for g in C.geoms() if g["solid"]]
    P, T = np.array([g["pos"] for g in G]), [g["type"] for g in G]
    R = np.array([L._mat(C.quat(g)) for g in G])
    rad = np.array([np.linalg.norm(g["size"]) if t == "box" else sum(g["size"]) for g, t in zip(G, T)])

    def sdf(X):
        best = np.full(len(X), 9.0)
        for i, g in enumerate(G):
            m = np.linalg.norm(X - P[i], axis=1) < rad[i] + 0.10
            if not m.any():
                continue
            q, s = (X[m] - P[i]) @ R[i], g["size"]
            if T[i] == "box":
                e = np.abs(q) - s
                d = np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)
            elif T[i] == "cylinder":
                e = np.stack([np.hypot(q[:, 0], q[:, 1]) - s[0], np.abs(q[:, 2]) - s[1]], 1)
                d = np.linalg.norm(np.maximum(e, 0), axis=1) + np.minimum(e.max(1), 0)
            elif T[i] == "capsule":
                z = np.clip(q[:, 2], -s[1], s[1])
                d = np.linalg.norm(q - np.stack([0 * z, 0 * z, z], 1), axis=1) - s[0]
            else:
                d = np.linalg.norm(q, axis=1) - s[0]
            best[m] = np.minimum(best[m], d)
        return best
    r = np.random.default_rng(0)
    rows = []
    for n, (v, f) in M.items():
        if n in soft or n.endswith(("_bed", "_joints", "_mortar")) or n.startswith(("house", "ceiling", "park", "pavement_far")):
            continue
        t = v[f]
        c = t.mean(1)
        nn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        a = np.linalg.norm(nn, axis=1) / 2
        z0 = L.ground(c[:, 0], c[:, 1])
        k = (c[:, 1] > L.CORRIDOR[0]) & (c[:, 1] < L.CORRIDOR[1]) & (c[:, 0] > -4) & (c[:, 0] < 26) & (c[:, 2] < z0 + 1.6) & (c[:, 2] > z0 - 0.03) & (a > 0)
        if n in ("pavement_slabs", "square_slabs", "stairs", "ramp", "kerb", "setts", "street", "gutter", "drain", "lobby_floor", "lobby_mat", "street_patch", "manhole"):
            k &= nn[:, 2] / np.maximum(2 * a, 1e-12) > (0.5 if n not in ("stairs", "kerb") else -1)       # what a wheel can touch; the inside of the joints does not count
        if k.sum() == 0:
            continue
        i = r.choice(np.flatnonzero(k), 3000, p=a[k] / a[k].sum())
        w = r.dirichlet((1, 1, 1), len(i))
        d = sdf((t[i] * w[..., None]).sum(1)) * 1e3
        rows.append((n, float(np.percentile(d, 99)), float(d.max()), float(np.percentile(d, 1)), float(np.median(np.abs(d)))))
    return rows


def main(path=os.path.join(HERE, "out", "visible.npz")):
    t = time.time()
    names, M, dyn, soft = load(path)
    W = World(M)
    names = [n for n in names if n in W.box]
    bad, seen, ok = overlaps(W, names)
    print(f"1 overlap   {len(names)} objects, {seen} pairs tested, {ok} built-in fixtures (roots, stems), {len(bad)} overlaps   [{time.time() - t:.0f} s]")
    for a, b, k, p, e in bad:
        print(f"    {a} x {b}: {k} triangles at {p}, extent mm {e}")
    S = support(W, names, soft)
    loose = [(g, n) for g, n in S if g > 1e-3]
    print(f"2 support   {len(S)} standing, hanging or lying objects, largest gap {1e3 * S[0][0]:.2f} mm, {len(loose)} above 1 mm")
    for g, n in loose:
        print(f"    {n}: {1e3 * g:.1f} mm")
    print("3 physics   visible surface against collision shapes near the route, mm (+ sticks out, - lies behind)")
    out = 0
    for n, p99, mx, p1, med in sorted(physics(M, soft), key=lambda q: -q[1]):
        ground = n in ("pavement_slabs", "square_slabs", "stairs", "ramp", "kerb", "street", "gutter", "lobby_floor", "street_patch", "manhole", "setts")
        flag = p99 > (2.0 if ground else 5.0)
        out += flag
        print(f"    {n:18s} 99 % below {p99:6.1f}  largest {mx:6.1f}  median {med:5.1f}  1 % {p1:7.1f} {'<-- sticks out' if flag else ''}")
    print("RESULT", "PASS" if not bad and not loose and not out else "FAIL", f"{len(bad)} overlaps, {len(loose)} hovering, {out} surfaces outside their collision shape")
    return bool(bad or loose or out)


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
