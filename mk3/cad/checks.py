"""
Verification from the finished geometry.   python mk3/cad/checks.py [module ...]
 1. interference: every pair of parts, bounding-box pruned (allowed: a thread in its member, declared links)
 2. joints: thread engagement, vendor thread depth, screw touches only its own stack
 3. floating parts: each part touches, or is linked to, another part of the same body
 4. envelope: stationary parts inside R_BODY / |y| <= Y_BODY / above the belly; nothing in another module's keep-out
Exits non-zero on any problem. Moving-part clearance is in sweep.py.
"""
import sys
import time

from OCP.BRepExtrema import BRepExtrema_DistShapeShape

import iface as I
from assemble import MODULES, build
from base import *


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


def interference(parts, ok, tol=0.05):
    B, out = [bb(p.shape) for p in parts], []
    for i, a in enumerate(parts):
        for k in range(i + 1, len(parts)):
            b = parts[k]
            if hit(B[i], B[k]) and frozenset((a.name, b.name)) not in ok:
                v = a.shape.intersect(b.shape).Volume()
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


def floating(parts, ok, gap=0.35):
    lonely, by = [], {}
    for p in parts:
        by.setdefault(p.body, []).append(p)
    for P in by.values():
        B = {p.name: bb(p.shape, gap) for p in P}
        for p in P:
            if len(P) > 1 and not any(q is not p and (frozenset((p.name, q.name)) in ok or (hit(B[p.name], B[q.name]) and
                       BRepExtrema_DistShapeShape(p.shape.wrapped, q.shape.wrapped).Value() < gap)) for q in P):
                lonely.append(p.name)
    return lonely


def envelope(parts):
    out = []
    shell = cyl(1000, (0, -400, 0), (0, 400, 0)).cut(cyl(I.R_BODY, (0, -401, 0), (0, 401, 0)))
    K = I.keepouts()
    owner = {"drive actuators": "wheel", "arm actuator F": "arm", "arm actuator R": "arm", "arm sweep F": "arm", "arm sweep R": "arm"}
    for p in parts:
        if p.body not in ("base", "mast"):
            continue
        b = bb(p.shape)
        if b[4] < S.BELLY_Z - 0.01:
            out.append((p.name, f"below the belly line: z {b[4]:.1f}"))
        if p.spec.get("sub") != "wheel" and max(-b[2], b[3]) > (I.Y_BODY + (5.0 if p.kind == "fastener" else 0.0)) + 0.01:
            out.append((p.name, f"outside |y| {I.Y_BODY}: {max(-b[2], b[3]):.1f}"))
        if max(math.hypot(x, z) for x in b[:2] for z in b[4:]) > I.R_BODY and p.shape.intersect(shell).Volume() > 0.5:
            out.append((p.name, f"outside radius {I.R_BODY}"))
        for k, sol in K.items():
            if p.spec.get("sub") == owner[k] or p.name.startswith("plate_"):
                continue
            for s in (sol if isinstance(sol, list) else [sol]):
                if hit(b, bb(s)) and p.shape.intersect(s).Volume() > 0.5:
                    out.append((p.name, f"inside keep-out '{k}'"))
                    break
    return out


def main(mods):
    t = time.time()
    parts, joints, links = build(mods, verbose=False)
    ok = allowed(joints, links)
    n = 0
    for name, r in (("interference", interference(parts, ok)), ("joints", joint_problems(joints)), ("floating", floating(parts, ok)),
                    ("envelope", envelope(parts))):
        n += len(r)
        print(f"{name}: {len(r)}" + ("" if not r else "\n   " + "\n   ".join(map(str, r[:40]))), flush=True)
    print(f"{len(parts)} parts, {len(joints)} joints, {n} problems, {time.time() - t:.0f} s")
    return n


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
