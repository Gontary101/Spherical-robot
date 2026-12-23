"""Does every single piece of the picture rest on something or hang on something? check_overlap.py asks that of whole objects (one poster on its wall
speaks for the other two of the same object); here each part of a mesh that is connected in itself is a piece.

    python3 check_pieces.py [visible.npz]          exit code 1 when a piece floats

Pieces nearer than GAP to one another hold together, but what has its hold straight below it lies or stands there and must be nearer than LIES; from the ground upwards everything must be reached. A piece that is not gets listed with its place, its
size and the distance to what is nearest."""
import collections
import os
import re
import sys
import time

import fcl
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HERE = os.path.dirname(os.path.abspath(__file__))
GAP, LIES = 0.003, 0.00105                                    # m: for what is fixed by a bracket or screw; for what lies or stands on something
GROUND = ("earth", "street", "setts", "trace_sand", "pavement", "square", "lane", "yard", "park_wall", "drain", "ramp", "stairs", "kerb", "gutter", "gully", "manhole", "passage", "zebra", "brook")       # what carries everything else
WALLS = ("house", "main_building", "church", "rampwall", "terrace_wall", "south_wall", "stair_cheek", "garden_wall", "gate_wall", "lobby", "passage_inside")            # their foot stands in the soil
# hanging and lying leaves, grass, sand: thousands of thin bits that litter.py, green.py and wind.py laid down one by one with their own test; the distance
LEAFY = re.compile(r"leaves$|^plant\d|^plant_|weed|ivy|moss|lawn|grass|lit_grit|cigarette|fly_|far_|flower|hedge|shrub|reed|_needles")
FAR = 60.0                                                   # m from the middle of the square: beyond it stands the backdrop, whose houses are seen as a few pixels
HOUSE = 0.030                                                # m: the tiles of a roof lie on battens and shutters hang on hooks that nobody sees and nobody modelled


def meant(name, size):
    """Why a piece of a house may hang free, or None."""
    s = sorted(size)
    if name.startswith("house") and s[0] < 0.001 and s[1] > 1.0:
        return "a card with the picture of a room, behind the pane of an upper window"
    if name.startswith("house") and s[2] < 0.10:
        return "leaf or flower of a window box, on a stalk too thin to be modelled"


def pieces(v, f):
    """Triangles of each connected part; corners at the same place count as one."""
    _, w = np.unique(np.round(v * 1e5).astype(np.int64), axis=0, return_inverse=True)
    g = w.ravel()[f]
    n = int(g.max()) + 1
    k = connected_components(coo_matrix((np.ones(len(g) * 2, np.int8), (np.r_[g[:, 0], g[:, 1]], np.r_[g[:, 1], g[:, 2]])), (n, n)), directed=False)[1][g[:, 0]]
    o = np.argsort(k, kind="stable")
    return np.split(f[o], np.flatnonzero(np.diff(k[o])) + 1)


def main(path=os.path.join(HERE, "out", "visible.npz")):
    t0, V = time.time(), np.load(path)
    name, tri, lo, hi, base = [], [], [], [], []
    for n in map(str, V["names"]):
        v, f = V[n + "|v"].astype(float), V[n + "|f"]
        if not len(f) or LEAFY.search(n) or np.hypot(*np.maximum(0, np.maximum(v[:, :2].min(0) - (8, 0), (8, 0) - v[:, :2].max(0)))) > FAR:
            continue
        ground, foot = n.startswith(GROUND) and not n.startswith(WALLS) and n != "street_name", v[f][..., 2].min()
        for q in [f] if ground else pieces(v, f):
            name.append(n)
            a = v[q].reshape(-1, 3)
            tri.append((v, q))
            lo.append(a.min(0))
            hi.append(a.max(0))
            base.append(ground or n.startswith(WALLS) and lo[-1][2] < foot + 0.05)
    lo, hi, base = np.array(lo), np.array(hi), np.array(base)
    N, model, high = len(name), {}, {}
    print(f"{N} pieces of {len(set(name))} objects, {time.time() - t0:.0f} s", flush=True)

    def body(i):
        if i not in model:
            v, q = tri[i]
            u, w = np.unique(q, return_inverse=True)
            m = fcl.BVHModel()
            m.beginModel(len(u), len(q))
            m.addSubModel(v[u], w.reshape(-1, 3))
            m.endModel()
            model[i] = fcl.CollisionObject(m, fcl.Transform())
        return model[i]

    def apart(i, j):
        """0 when they cut each other"""
        return max(0.0, fcl.distance(body(i), body(j), fcl.DistanceRequest(), fcl.DistanceResult()))

    def holds(i, j):
        """Does i, which is held, hold j?"""
        r = fcl.DistanceResult()
        d = fcl.distance(body(i), body(j), fcl.DistanceRequest(enable_nearest_points=True), r)
        if d <= LIES or d > GAP:
            return d <= LIES
        up = (np.asarray(r.nearest_points[1]) - np.asarray(r.nearest_points[0]))[2] / d
        if up > 0.8:                                          # it lies on i, too high; something else may still hold it
            high[j] = (d, name[i])
        return up <= 0.8
    held, todo = base.copy(), collections.deque(np.flatnonzero(base))
    tests = turn = 0
    while todo:                                              # from the ground on: what touches something that is held is held
        if turn % 1000 == 0:
            rest = np.flatnonzero(~held)
            rest = rest[np.argsort(lo[rest, 0])]
            wide = hi[rest, 0] - lo[rest, 0]
            narrow = rest[wide <= 0.3]
            nlo, nhi = lo[narrow], hi[narrow]
            broad = rest[wide > 0.3]
        turn += 1
        i = todo.popleft()
        a, b = np.searchsorted(nlo[:, 0], (lo[i, 0] - GAP - 0.3, hi[i, 0] + GAP))               # sorted by x: most of them need not be looked at
        near = np.r_[narrow[a:b][(nlo[a:b] <= hi[i] + GAP).all(1) & (nhi[a:b] >= lo[i] - GAP).all(1)], broad[(lo[broad] <= hi[i] + GAP).all(1) & (hi[broad] >= lo[i] - GAP).all(1)]]
        for j in near[~held[near]]:
            tests += 1
            if holds(i, j):
                held[j] = True
                todo.append(j)
    free = np.flatnonzero(~held)
    bad, fine = 0, collections.Counter()
    seen = set()
    for i in free:                                           # what floats together is one line
        if i in seen:
            continue
        group, q = [], [i]
        seen.add(i)
        while q:
            k = q.pop()
            group.append(k)
            for j in free[(lo[free] <= hi[k] + GAP).all(1) & (hi[free] >= lo[k] - GAP).all(1)]:
                if j not in seen and apart(k, j) <= GAP:
                    seen.add(j)
                    q.append(j)
        a, b = lo[group].min(0), hi[group].max(0)
        r, best, what = 0.02, 9.0, "nothing"
        while best > r and r < 1.3:                          # the nearest thing that is held
            r *= 2
            for j in np.flatnonzero(held & (lo <= b + r).all(1) & (hi >= a - r).all(1)):
                d = min(apart(k, j) for k in group[:40])
                if d < best:
                    best, what = d, name[j]
        names = collections.Counter(name[k] for k in group)
        why = meant(name[i], (hi[group] - lo[group]).max(0)) or (all(n.startswith(("house", "main_building", "valance")) for n in names) and best <= HOUSE and "roof tile or shutter, fixed by battens and hooks" or None)
        bad += why is None
        if why:
            fine[why] += len(group)
            continue
        print("  FLOATS   " + ", ".join(f"{n} ({c})" for n, c in names.most_common(3)), "middle", ((a + b) / 2).round(3).tolist(), "size mm", (1e3 * (b - a)).round(1).tolist(),
              f"{1e3 * best:.1f} mm from {what}" if best < 9 else "nothing within a metre", flush=True)
    for w, c in fine.items():
        print(f"  right as it is: {c} pieces: {w}")
    print("RESULT", "FAIL" if bad else "PASS", f"pieces: {N} pieces, {tests} pairs measured, {bad} float (more than {1e3 * GAP:.0f} mm from everything that is held, or more than {1e3 * LIES:.0f} mm above what they lie on), {time.time() - t0:.0f} s")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
