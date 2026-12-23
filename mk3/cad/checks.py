"""
Verification from the finished geometry.   python mk3/cad/checks.py [module ...]
 1. interference: every pair of parts, bounding-box pruned (allowed: a thread in its member, declared links)
 2. joints: thread engagement, vendor thread depth, screw touches only its own stack
 3. floating parts: every body hangs together over contacts and declared links
 4. envelope: stationary parts between the plates (R_BODY, belly line) or inside the bowls (iface.pod_envelope), wheels clear of the bowls
    by BOWL_GAP; nothing in another module's keep-out
 5. meshes: every made part of the body can be filled with solid elements of the size that calc_drop.py uses, and side plates, pan and deck have no
    edge shorter and no face narrower than mesher.SHORT
Exits non-zero on any problem. Moving-part clearance is in sweep.py.

The wheels repeat about the axle and left equals right turned over, so many pairs are the same pair in another place. Such copies are
recognised by volume, area, position and inertia of both parts relative to each other and solved once.
Before a pair is solved exactly, the distance of its triangulated surfaces is taken: pairs more than FAR apart are skipped unless one part is
inside the other. That cannot hide an overlap: tri.py measures how far the triangles are from the real surfaces, and the distance must also be more
than the two errors together, so the real surfaces of a skipped pair do not meet; then each solid lies wholly inside or wholly outside the other,
and one point of it tells.
--full uses neither shortcut: every pair of parts with touching boxes is solved exactly.
"""
import json
import multiprocessing
import re
import sys
import tempfile
import time

import fcl
import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_OUT

import iface as I
import mesher
from assemble import MODULES, build
from base import *
from stamp import commit
from tri import surface

FAR = 0.1


def bb(s, g=0.0):
    b = s.BoundingBox()
    return (b.xmin - g, b.xmax + g, b.ymin - g, b.ymax + g, b.zmin - g, b.zmax + g)


def hit(a, b):
    return not (a[1] < b[0] or b[1] < a[0] or a[3] < b[2] or b[3] < a[2] or a[5] < b[4] or b[5] < a[4])


def allowed(joints, links):
    ok = {frozenset(l[:2]) for l in links}
    for j in joints:
        m = j.info.get("tapped_in") or j.info.get("insert_in") or j.info.get("pem_in")
        if m:
            ok |= {frozenset((j.name, m)), frozenset((f"{j.name}_insert", m)), frozenset((f"{j.name}_pem", m)),
                   frozenset((j.name, f"{j.name}_insert")), frozenset((j.name, f"{j.name}_pem"))}
        ok.add(frozenset((j.name, f"{j.name}_nut")))
    return ok


class Congruent:
    """Remembers a result per pair of parts up to a turn about the axle and turning the robot over about x."""

    def __init__(self, parts, on=True):
        self.on, self.memo, self.hits, self.f = on, {}, 0, {}
        for p in parts if on else ():
            c = p.shape.Center()
            r = math.hypot(c.x, c.z)
            if r > 1.0:                                             # a part centred on the axle has no angle of its own
                self.f[id(p)] = (p.shape.Volume(), p.shape.Area(), r, c.y, math.atan2(c.z, c.x), np.array(cq.Shape.matrixOfInertia(p.shape)))

    def _local(self, p, s):
        v, a, r, y, phi, M = self.f[id(p)]
        er, ey = np.array([math.cos(phi), 0, math.sin(phi)]), np.array([0, s, 0.0])
        F = np.array([er, ey, np.cross(er, ey)]).T
        q = F.T @ M @ F
        q = np.round(q / np.trace(q), 5) + 0.0
        return (f"{v:.6g}", f"{a:.6g}", round(r, 3), round(s * y, 3) + 0.0, *q[np.triu_indices(3)]), s * phi

    def __call__(self, a, b, solve):
        if id(a) not in self.f or id(b) not in self.f:
            return solve()
        s = 1.0 if self.f[id(a)][3] >= 0 else -1.0
        (ka, fa), (kb, fb) = self._local(a, s), self._local(b, s)
        key = (ka, kb, round(math.degrees(fb - fa) % 360.0, 3) % 360.0)
        if key in self.memo:
            self.hits += 1
        else:
            self.memo[key] = solve()
        return self.memo[key]


class Apart:
    """Says for certain that two parts do not overlap, or that it does not know."""

    def __init__(self):
        self.o = {}

    def _mesh(self, p):
        if id(p) not in self.o:
            v, f, err = surface(p.shape, 0.4 * FAR)
            m = fcl.BVHModel()
            m.beginModel(len(v), len(f))
            m.addSubModel(v, f)
            m.endModel()
            self.o[id(p)] = fcl.CollisionObject(m), err
        return self.o[id(p)]

    def distance(self, a, b):
        return fcl.distance(self._mesh(a)[0], self._mesh(b)[0], fcl.DistanceRequest(), fcl.DistanceResult())

    def __call__(self, a, b, A, B):
        if self.distance(a, b) <= max(FAR, self._mesh(a)[1] + self._mesh(b)[1] + .01):
            return False
        return not self._in(a, b, A, B) and not self._in(b, a, B, A)

    @staticmethod
    def _in(a, b, A, B):
        """The surfaces do not meet: is a solid of a inside a solid of b?"""
        if len(a.shape.Solids()) == 1 and any(A[k] < B[k] - .1 or A[k + 1] > B[k + 1] + .1 for k in (0, 2, 4)):
            return False                                            # its box sticks out
        return any(BRepClass3d_SolidClassifier(w.wrapped, gp_Pnt(*q.Vertices()[0].toTuple()), 1e-3).State() != TopAbs_OUT for q in a.shape.Solids() for w in b.shape.Solids())


def interference(parts, ok, tol=0.05, full=False, apart=None):
    B, out, same, apart = [bb(p.shape) for p in parts], [], Congruent(parts, not full), apart or Apart()
    for i, a in enumerate(parts):
        for k in range(i + 1, len(parts)):
            b = parts[k]
            if hit(B[i], B[k]) and frozenset((a.name, b.name)) not in ok:
                v = same(a, b, lambda: 0.0 if not full and apart(a, b, B[i], B[k]) else a.shape.intersect(b.shape).Volume())
                if v > tol:
                    out.append((a.name, b.name, round(v, 2)))
    return out


def joint_problems(joints):
    bad = []
    for j in joints:
        i, d = j.info, j.info["d"]
        if j.end == "tap":
            need = kernel.ENGAGE.get(i.get("tapped_material"), 1.5) * d if j.max_engage is None else 0.6 * j.max_engage
            if i["engagement"] + 1e-6 < need:
                bad.append((j.name, f"engagement {i['engagement']} < {need:.1f} in {i['tapped_in']} ({i.get('tapped_material')})"))
            if j.max_engage is not None and i["engagement"] > j.max_engage + 1e-6:
                bad.append((j.name, f"engagement {i['engagement']} > vendor thread {j.max_engage}"))
    return bad


def floating(parts, ok, gap=0.35, mesh=None):
    """Each body must hang together: from any part to any other over contacts (closer than gap) and declared links. Returns the clusters that do not."""
    mesh, out, by = mesh or Apart(), [], {}
    for p in parts:
        by.setdefault({"mast": "base"}.get(p.body, p.body), []).append(p)
    links = {}
    for q in ok:
        for n in q:
            links.setdefault(n, set()).update(q)
    for body, P in by.items():
        B, left, C = {p.name: bb(p.shape, gap) for p in P}, {p.name: p for p in P}, []
        while left:
            todo, c = [left.pop(next(iter(left)))], []
            while todo:
                p = todo.pop()
                c.append(p.name)
                near = [q for q in left.values() if q.name in links.get(p.name, ()) or hit(B[p.name], B[q.name]) and mesh.distance(p, q) < gap]
                for q in near:
                    todo.append(left.pop(q.name))
            C.append(c)
        out += [(body, f"{len(c)} parts not connected to the rest", *c[:6]) for c in sorted(C, key=len)[:-1]]
    return out


def envelope(parts):
    out = []
    slab = cyl(I.R_BODY, (0, -I.Y_BODY, 0), (0, I.Y_BODY, 0)).cut(box(-400, 400, -400, 400, -400, S.BELLY_Z))
    heads = [cyl(I.R_BODY, (0, s * I.Y_BODY, 0), (0, s * (I.Y_BODY + 5.0), 0)) for s in (1, -1)]         # screw heads on the plates
    pods = {s: I.pod_envelope(s) for s in (1, -1)}
    free = {s: I.pod_envelope(s, I.BOWL_GAP) for s in (1, -1)}
    K = I.keepouts()
    owner = {"drive actuators": "wheel", "arm actuator F": "arm", "arm actuator R": "arm", "arm sweep F": "arm", "arm sweep R": "arm"}
    for p in parts:
        b = bb(p.shape)
        if p.body in ("wheelL", "wheelR"):
            near = math.hypot(max(b[0], -b[1], 0), max(b[4], -b[5], 0))                                   # radius of the box's nearest point
            if near > I.POD_R1[0][1] + I.BOWL_GAP or min(abs(b[2]), abs(b[3])) > I.POD_Y[1] + I.BOWL_GAP:
                continue
            v = p.shape.intersect(free[1 if p.body == "wheelL" else -1])
            if v.Volume() > 0.5:
                q = v.BoundingBox()
                out.append((p.name, f"{v.Volume():.0f} mm3 in the bowl's stationary space, |y| down to {min(abs(q.ymin), abs(q.ymax)):.1f}"))
        if p.body not in ("base", "mast"):
            continue
        inside = -b[2] <= I.Y_BODY + .01 and b[3] <= I.Y_BODY + .01 and b[4] >= S.BELLY_Z - .01 and max(math.hypot(x, z) for x in b[:2] for z in b[4:]) <= I.R_BODY
        if not inside and p.spec.get("sub") != "wheel":
            rest = p.shape.cut(slab, *pods.values(), *(heads if p.kind == "fastener" else []))
            if rest.Volume() > 0.5:
                q = rest.BoundingBox()
                out.append((p.name, f"{rest.Volume():.0f} mm3 outside the body and the bowls: x {q.xmin:.0f} ... {q.xmax:.0f}, y {q.ymin:.1f} ... {q.ymax:.1f}, z {q.zmin:.1f} ... {q.zmax:.1f}"))
        for k, sol in K.items():
            if p.spec.get("sub") == owner[k] or p.name.startswith("plate_"):
                continue
            for s in (sol if isinstance(sol, list) else [sol]):
                if hit(b, bb(s)) and p.shape.intersect(s).Volume() > 0.5:
                    out.append((p.name, f"inside keep-out '{k}'"))
                    break
    return out


SHEETS = re.compile(r"plate_[LR]|belly_pan|deck").fullmatch
SOFT = re.compile(r"foam|led|tpu|rubber|rope|silicone|plate_rim").search         # carry no load: cables, light, pads; the printed rim has its own mesh in calc_ring.py


def meshes(parts):
    out, seen, jobs = [], set(), []
    for p in parts:
        if SHEETS(p.name):
            out += [(p.name, f"{what} of {w} mm at {at}") for what, w, at in mesher.slivers(p.shape)]
    with tempfile.TemporaryDirectory(prefix="mesh_") as tmp:
        for p in parts:
            c = p.shape.Center()
            k = (round(p.shape.Volume(), 1), round(p.shape.Area(), 1), round(abs(c.x), 1), round(abs(c.y), 1), round(abs(c.z), 1))      # left and right, once
            if p.body not in ("base", "mast") or p.kind in ("cots", "fastener", "consumable") or SOFT(f"{p.rho} {p.render} {p.name}") or k in seen:
                continue
            seen.add(k)
            f = os.path.join(tmp, p.name + ".brep")
            p.shape.exportBrep(f)
            jobs.append((p.name, f))
        with multiprocessing.get_context("spawn").Pool(2) as pool:
            for name, way, said, n in pool.imap_unordered(mesher.alone, jobs):
                if way is None or way and SHEETS(name):               # the plates at once: with the rest of the frame round them the other ways soon run out as well
                    out.append((name, "no solid mesh: " + "; ".join(q.strip() for q in said)))
                elif way:
                    print(f"   {name}: meshed at the {way + 1}. try", flush=True)
    print(f"   {len(jobs)} parts meshed alone", flush=True)
    return out


def main(mods, full=False):
    t = time.time()
    parts, joints, links = build(mods, verbose=False)
    ok = allowed(joints, links)
    held = ok
    if tuple(mods) != tuple(MODULES):                                 # some modules only: what is linked to a part that is not here is held by it
        here = {p.name for p in parts}
        edge = sorted({n for q in ok if not q <= here for n in q & here})
        held = ok | {frozenset(q) for q in zip(edge, edge[1:])}
    n, m, out = 0, Apart(), {}
    for name, f in (("interference", lambda: interference(parts, ok, full=full, apart=m)), ("joints", lambda: joint_problems(joints)),
                    ("floating", lambda: floating(parts, held, mesh=m)), ("envelope", lambda: envelope(parts)), ("meshes", lambda: meshes(parts))):
        r = f()
        out[name] = r
        n += len(r)
        print(f"{name}: {len(r)}" + ("" if not r else "\n   " + "\n   ".join(map(str, r[:40]))), flush=True)
    if tuple(mods) == tuple(MODULES):
        os.makedirs(OUT, exist_ok=True)
        json.dump(dict(commit=commit(), full=full, parts=len(parts), joints=len(joints), problems=out), open(os.path.join(OUT, "checks.json"), "w"), indent=1)
    print(f"{len(parts)} parts, {len(joints)} joints, {n} problems, {time.time() - t:.0f} s")
    return n


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES, "--full" in sys.argv) else 0)
