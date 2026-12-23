"""
Shape of the tread where an edge or flat ground presses it in, for the pictures: mk3/out/pad_on_edge.json (read by demo/film/touch.py).
    python3 mk3/cad/pad_shapes.py [file]      # four finite element runs side by side (JOBS=n: n of them), needs CalculiX (ccx)
How deep the wheel sinks under each load, and how much of that the shell under the rubber gives, comes from tyre.py. The rubber's own movement comes from here: a section across the
axle, plane strain, large deflection, contact with the ground and between the walls of the cells (neo-Hooke, no friction).
"""
import json
import math
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import gmsh
import numpy as np
import shapely

import tyre
import wheel as W

LOADS = dict(edge=(172, 400, 600), flat=(172, 400, 600, 900, 1200, 1440, 1800, 2200))       # N on one wheel: half the robot at rest ... 1440: what it may bear 20,000 times; 2180: once (README.md)
R_EDGE, SPAN = 9.0, 80.0                                             # nosing of the stairs; half length of the flat ground
C = W.CELL
# inner radius (held), border of the two materials, tread; second material's share of the rubber's stiffness (blocks with gaps); mesh; stiffness of the contact, MPa per 0.02 mm
CROWN = dict(rs=W.SEAT, rb=C["r1"] + C["band"], rt=297.0, share=0.68, h=1.2, cells=True, kc=50.0)
RIB = dict(rs=291.2, rb=291.9, rt=296.0, share=1.0, h=0.6, cells=False)                    # closed rib of the side pads on the shell's skin
# half angle of the section in degrees; pressed in by, mm; largest step is 1 / steps of it
RUNS = {("crown", "edge"): dict(CROWN, half=14.0, depth=6.0, steps=20), ("crown", "flat"): dict(CROWN, half=14.0, depth=5.8, steps=28),
        ("rib", "edge"): dict(RIB, half=8.0, depth=3.3, steps=20, kc=500.0), ("rib", "flat"): dict(RIB, half=9.0, depth=2.2, steps=34, kc=1000.0)}


def P(r, a):
    return r * math.sin(a), -r * math.cos(a)


def mesh(rs, rb, rt, h, half, cells):
    """Six-node triangles; walls of the cells as (left, right) lists of (r, angle)."""
    gmsh.initialize(["-nt", "1"], interruptible=False)
    gmsh.option.setNumber("General.Terminal", 0)
    o, H = gmsh.model.occ, math.radians(half)

    def ring(a, b):
        c = o.addPoint(0, 0, 0)
        q = [o.addPoint(*P(r, t), 0) for r, t in ((a, -H), (a, H), (b, H), (b, -H))]
        return 2, o.addPlaneSurface([o.addCurveLoop([o.addCircleArc(q[0], c, q[1]), o.addLine(q[1], q[2]), o.addCircleArc(q[2], c, q[3]), o.addLine(q[3], q[0])])])
    S, voids = [ring(rs, rb), ring(rb, rt)], []
    if cells:
        turn, rm, w = 2 * math.pi / C["N"], (C["r0"] + C["r1"]) / 2, C["w"] / 2
        wall = ((C["r0"], 0.0), (rm, C["k"]), (C["r1"], 0.0))
        n = int(H / turn) + 2
        for i in range(-n, n):
            a = (i + 0.25) * turn
            if a >= -H + .006 and a + turn + C["k"] / rm <= H - .006:
                voids.append(([(r, a + (k + w) / r) for r, k in wall], [(r, a + turn + (k - w) / r) for r, k in wall[::-1]]))
        V = []
        for l, r in voids:
            q = [o.addPoint(*P(*p), 0) for p in l + r]
            V.append((2, o.addPlaneSurface([o.addCurveLoop([o.addLine(q[i], q[(i + 1) % len(q)]) for i in range(len(q))])])))
        S = o.cut(S[:1], V)[0] + S[1:]
    o.fragment(S[:1], S[1:])
    o.removeAllDuplicates()
    o.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", h / 3)
    gmsh.model.mesh.generate(2)
    gmsh.model.mesh.setOrder(2)
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    pos = np.zeros(int(tags.max()) + 1, int)
    pos[tags.astype(int)] = np.arange(len(tags))
    T = []
    for _, t in gmsh.model.getEntities(2):
        kinds, _, nodes = gmsh.model.mesh.getElements(2, t)
        T += [n.reshape(-1, 6).astype(int) for k, n in zip(kinds, nodes) if k == 9]
    gmsh.finalize()
    X, T = xyz.reshape(-1, 3)[:, :2], pos[np.vstack(T)]
    a, b = X[T[:, 1]] - X[T[:, 0]], X[T[:, 2]] - X[T[:, 0]]
    turned = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] < 0
    T[turned] = T[turned][:, [0, 2, 1, 5, 4, 3]]
    return X, T, voids


def ground(kind, y0):
    """Three rows of nodes along the ground's surface, the first on it."""
    if kind == "flat":
        return [(x, y0 - .5 * j) for x in np.linspace(-SPAN, SPAN, 161) for j in range(3)]
    q, out = R_EDGE * math.pi / 4, []
    for u in np.linspace(-q - 13, q + 13, 121):
        a, t = math.copysign(min(abs(u), q) / R_EDGE, u), max(abs(u) - q, 0) * math.sqrt(.5)
        out += [((R_EDGE - .5 * j) * math.sin(a) + math.copysign(t, u), y0 - R_EDGE + (R_EDGE - .5 * j) * math.cos(a) - t) for j in range(3)]
    return out


def walls(X, free, voids):
    """Pairs of surfaces inside a cell that can meet: wall and wall, wall and floor, a wall with itself at its kink."""
    r0, r1, rm = C["r0"], C["r1"], (C["r0"] + C["r1"]) / 2
    for l, r in voids:
        am = np.mean([a for _, a in l + r])
        if abs(am) > math.radians(6.5):
            continue
        L, Q = (shapely.LineString([P(*p) for p in s]) for s in (l, r))
        corner = shapely.MultiPoint([P(*p) for p in (l[0], l[-1], r[0], r[-1])])
        left, right, up, down, floor = [], [], [], [], []
        for face, nodes in free:
            p = X[list(nodes)].mean(0)
            rr, a, pt = math.hypot(*p), math.atan2(p[0], -p[1]), shapely.Point(p)
            if not r0 - .01 < rr < r1 + .01 or abs(a - am) > math.radians(4):
                continue
            if pt.distance(L) < .03:
                left += [face] if min(rr - r0, r1 - rr) > .5 else []
            elif pt.distance(Q) < .03:
                right.append(face)
                if abs(rr - rm) > .5:
                    (up if rr > rm else down).append(face)
            elif min(abs(rr - r0), abs(rr - r1)) < .03 and l[0][1] - .004 < a < r[-1][1] + .004 and pt.distance(corner) > .4:
                floor.append(face)
        yield from ((a, b) for a, b in ((left, right + floor), (up, down), (up + down, floor)) if a and b)


def press(kind, rs, rb, rt, share, h, cells, kc, half, depth, steps):
    """Angles (deg) of the tread's nodes, depths, and their movement at each depth."""
    X, T, voids = mesh(rs, rb, rt, h, half, cells)
    r, n, inner = np.hypot(*X.T), len(X), np.hypot(*X[T[:, :3]].mean(1).T) < rb
    T = np.vstack([T[inner], T[~inner]])
    sides = {}
    for e, t in enumerate(T, 1):
        for s, (a, b) in enumerate(((0, 1), (1, 2), (2, 0)), 1):
            sides.setdefault((min(t[a], t[b]), max(t[a], t[b])), []).append((e, s))
    free = [(f[0], q) for q, f in sides.items() if len(f) == 1]
    G = ground(kind, -rt - .002)
    m, g = len(G) // 3, lambda i, j: n + 1 + 3 * i + j
    line = lambda f: "".join(f"{e},S{s}\n" for e, s in f)
    s = "*NODE\n" + "".join(f"{i},{x:.6f},{y:.6f},0\n" for i, (x, y) in enumerate(np.vstack([X, G]), 1))
    for name, a, b in (("C", 0, inner.sum()), ("B", inner.sum(), len(T))):
        s += f"*ELEMENT,TYPE=CPE6,ELSET={name}\n" + "".join(f"{e + 1}," + ",".join(str(i + 1) for i in T[e]) + "\n" for e in range(a, b))
    s += "*ELEMENT,TYPE=CPE8R,ELSET=G\n"
    for e, i in enumerate(range(0, m - 1, 2), len(T) + 1):
        s += f"{e}," + ",".join(map(str, (g(i, 2), g(i + 2, 2), g(i + 2, 0), g(i, 0), g(i + 1, 2), g(i + 2, 1), g(i + 1, 0), g(i, 1)))) + "\n"
    for name, E in (("C", W.E_TPU), ("B", W.E_TPU * share)):         # Poisson's ratio 0.45
        s += f"*MATERIAL,NAME={name}\n*HYPERELASTIC,NEO HOOKE\n{E / 5.8:.5f},{.6 / E:.6f}\n*SOLID SECTION,ELSET={name},MATERIAL={name}\n1.\n"
    s += "*MATERIAL,NAME=G\n*ELASTIC\n2e5,.3\n*SOLID SECTION,ELSET=G,MATERIAL=G\n1.\n*SURFACE,NAME=SL\n" + line(f for f, q in free if (r[list(q)] > rt - 1e-3).all())
    s += "*SURFACE,NAME=MA\n" + "".join(f"{e},S3\n" for e in range(len(T) + 1, len(T) + 1 + (m - 1) // 2))
    s += f"*SURFACE INTERACTION,NAME=I\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n{kc},0.02\n*CONTACT PAIR,INTERACTION=I,TYPE=SURFACE TO SURFACE\nSL,MA\n"
    for i, (a, b) in enumerate(walls(X, free, voids)):
        s += f"*SURFACE,NAME=S{i}\n{line(a)}*SURFACE,NAME=M{i}\n{line(b)}*CONTACT PAIR,INTERACTION=I,TYPE=SURFACE TO SURFACE\nS{i},M{i}\n"
    s += "*NSET,NSET=GN\n" + "".join(f"{n + 1 + i},\n" for i in range(len(G))) + "*NSET,NSET=IN\n" + "".join(f"{i + 1},\n" for i in np.flatnonzero(r < rs + 1e-3))
    s += f"*BOUNDARY\nIN,1,2\nGN,1,2\n*STEP,NLGEOM,INC=300\n*STATIC\n0.04,1.,1e-5,{1 / steps}\n*BOUNDARY\nGN,2,2,{depth}\n*NODE FILE,FREQUENCY=1\nU\n*END STEP\n"
    with tempfile.TemporaryDirectory() as tmp:
        with open(tmp + "/p.inp", "w") as f:
            f.write(s)
        log = subprocess.run(["ccx", "p"], cwd=tmp, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"}).stdout
        d, U, disp = [0.0], [np.zeros((n, 2))], False
        for l in open(tmp + "/p.frd"):
            if l.startswith("  100CL"):
                at = float(l[12:24]) * depth
            elif l.startswith(" -4"):
                disp = l.split()[1] == "DISP"
                if disp:
                    d.append(at)
                    U.append(np.zeros((n, 2)))
            elif disp and l.startswith(" -1") and int(l[3:13]) <= n:
                U[-1][int(l[3:13]) - 1] = float(l[13:25]), float(l[25:37])
    assert d[-1] > .999 * depth, f"CalculiX stopped at {d[-1]:.2f} of {depth} mm\n{log[-600:]}"
    t = np.flatnonzero(abs(r - rt) < 2e-3)
    a = np.degrees(np.arctan2(X[t, 0], -X[t, 1]))
    o = np.argsort(a)
    return a[o], np.array(d), np.array(U)[:, t[o]]


def main(to):
    T = tyre.Tyre(dict(crown_pad=W.crown_pad(), side_pad=W.side_pad(), shell=W.shell()))
    sink = {}                                                        # depth of the ground in the free outline, and the give of what lies under the rubber
    for kind, loads in LOADS.items():
        for load in loads:
            d = T.sink(load, kind)
            T.press(d, kind)
            u, need = T.C @ T.p, d - T.gap
            i = int(np.argmax(need - u[:-1]))                        # where the rib is pressed most
            sink["crown", kind, load], sink["rib", kind, load] = (d, float(u[-1])), (float(need[i]), float(u[i]))
    # gmsh is not made for threads, and a process of its own for each run costs nothing
    with ThreadPoolExecutor(int(os.environ.get("JOBS", 4))) as pool:
        out = pool.map(lambda k: subprocess.run([sys.executable, __file__, "--run", *k], stdout=subprocess.PIPE, text=True, check=True).stdout, RUNS)
        shape = {k: [np.array(x) for x in json.loads(o.splitlines()[-1])] for k, o in zip(RUNS, out)}

    def part(pad, kind):
        a, d, U = shape[pad, kind]
        res = {}
        for load in LOADS[kind]:
            need, under = sink[pad, kind, load]
            assert need - under <= d[-1], f"{pad}, {kind}, {load} N: pressed by {need - under:.2f} mm, calculated up to {d[-1]:.2f}: more depth in RUNS"
            q = np.array([[np.interp(need - under, d, U[:, i, j]) for j in (0, 1)] for i in range(len(a))]) + (0, under)
            res[f"{need:.2f}"] = dict(load=load, rubber=round(need - under, 2), under=round(under, 2), tread=[[round(float(x), 3) for x in (b, *v)] for b, v in zip(a, q)])
            print(f"{pad:5} {kind:4} {load:5} N: {need:.2f} mm deep, {under:.2f} of them under the rubber; tread moves {q[:, 1].max():.2f} mm inwards")
        return res
    o = dict(note="Tyre of the frozen wheel pressed in by an edge and by flat ground, section across the axle; mm, deg. Made by cad/pad_shapes.py. One wheel carries 172 N (half the robot at rest), 400 N, "
                  "600 N (repeated limit on an edge), on flat ground up to 1440 N (limit for 20,000 times) and 2200 N (limit for once: 2180). Nothing is given beyond that: do not stretch the last shape. Edge: 90 deg, R 9 (the stairs' nosing), "
                  "pointing at the axle. Keys: how deep the ground reaches into the free outline there. tread: [angle from the edge or from the middle of the contact, dx, dy], the movement of the tread's "
                  "surface, x along the way, y inwards; it contains `under`, the give of what lies under the rubber (seat of the crown pad, skin of the shoulder), `rubber` is the rest. shapes: crown pad on "
                  "the edge (free tread at r 297); flat: crown pad on flat ground; rib.shapes, rib.flat: closed rib of the side pads beside the crown, |y| 107 ... 119, free surface at r 296 ... 291, where "
                  "it stands 1.6 mm less far out than the crown. The calculation has no grooves between the crown's blocks; the rib has none in reality either. Loads from cad/tyre.py.",
             version=2, shapes=part("crown", "edge"), flat=part("crown", "flat"), rib=dict(shapes=part("rib", "edge"), flat=part("rib", "flat")))
    with open(to, "w") as f:
        json.dump(o, f, separators=(",", ":"))
    print("->", to)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--run"]:
        pad, kind = sys.argv[2:]
        print(json.dumps([x.tolist() for x in press(kind, **RUNS[pad, kind])]))
    else:
        main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out", "pad_on_edge.json"))
