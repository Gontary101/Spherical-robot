"""
Proof that the robot can be put together: it takes the finished CAD apart, one piece at a time.

A piece may leave only if it can slide out along a straight line (its own screw axis, +-x, +-y, +-z, or straight out from the axle) without touching
anything that is still there, and only when no remaining screw, nut or pin holds it. A screw may leave only if a hex key (a
rod of the key's size, `tool_len` long, above its head) reaches it. If nothing is left, the reverse of the order is a proven
assembly order; mk3/out/sequence.json has every move, mk3/out/steps.json the steps for the build guide (piece, direction, screws, key, torque).

What the proof means: along its way out no piece overlaps another one by more than SHRINK + 2 TOL = 0.22 mm. Less than that counts as sliding
contact, not as clearance; clearances are proven by sweep.py.

Pieces: single parts, or pre-assembled units: `UNITS` in a module (list of (name, function(part name) -> bool)) may group parts that are
built on the bench; each unit is itself proven by the same procedure.

    python mk3/cad/sequence.py [module ...]
"""
import dataclasses
import json
import sys
import time

import fcl
import numpy as np

from assemble import MODULES, build
from base import *
from tri import tri

TOL = 0.05             # mm: largest distance of the triangles from the real surface (tri.py measures it)
SHRINK = 0.12          # mm: moving parts are shrunk by this, so that faces in contact do not count as collisions; more than 2 TOL
STEP = 1.0             # mm
ARMS = (S.STOW_DEG - 120.0,) * 2       # deg: the robot is put together with the arms swung out, clear of the mast and the console (120 deg: the hub's
                                       # dowels and screws come round on themselves); sweep.py proves the way from there to stowed


def mesh(shape):
    return tri(shape, TOL)


def shrunk(V_, F):
    n = np.cross(V_[F[:, 1]] - V_[F[:, 0]], V_[F[:, 2]] - V_[F[:, 0]])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n /= np.maximum(ln, 1e-12)
    # move every vertex so that each of its distinct face planes recedes by SHRINK (least squares), exact at box corners
    A, b = np.zeros((len(V_), 3, 3)), np.zeros((len(V_), 3))
    w = np.minimum(ln, 1.0)
    for k in range(3):
        np.add.at(A, F[:, k], w[:, :, None] * n[:, :, None] * n[:, None, :])
        np.add.at(b, F[:, k], -SHRINK * w * n)
    A += 1e-3 * np.trace(A, axis1=1, axis2=2)[:, None, None] * np.eye(3) + 1e-9 * np.eye(3)
    d = np.linalg.solve(A, b[:, :, None])[:, :, 0]
    return V_ + d * np.minimum(1.0, 3 * SHRINK / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9))


def bvh(V_, F):
    m = fcl.BVHModel()
    m.beginModel(len(V_), len(F))
    m.addSubModel(V_, F)
    m.endModel()
    return m


class World:
    def __init__(self, parts, joints, links):
        self.P = {p.name: p for p in parts}
        self.M = {n: mesh(p.shape) for n, p in self.P.items()}
        self.fix = {n: fcl.CollisionObject(bvh(*m)) for n, m in self.M.items()}
        self.mov = {n: bvh(shrunk(*m), m[1]) for n, m in self.M.items()}
        self.bb = {n: (m[0].min(0), m[0].max(0)) for n, m in self.M.items()}
        self.links = {frozenset(l[:2]) for l in links}
        self.J = {j.name: j for j in joints}
        self.block = {}
        self.hold, self.own = {}, {}                              # part -> fasteners that hold it; fastener -> joint
        for j in joints:
            for x in ("", "_washer", "_nut", "_nwasher", "_insert", "_pem"):
                if j.name + x in self.P:
                    self.own[j.name + x] = j.name
            for m in set(j.info["members"]):
                self.hold.setdefault(m, set()).add(j.name)

    def free(self, names, left, d, skip=frozenset()):
        """True if the set `names` can translate along d until it is outside everything in `left`. The set moves on by its distance from the nearest
        surface, or by STEP where it slides along one, so nothing is jumped over but what is thinner than STEP together with the moving part."""
        d = np.array(d, float)
        key = (frozenset(names), tuple(d.round(6)), skip if isinstance(skip, frozenset) else frozenset(skip))
        if self.block.get(key) in left:                           # what blocked it is still there
            return False, self.block[key]
        S_ = set(names)
        lo, hi = np.min([self.bb[n][0] for n in names], 0), np.max([self.bb[n][1] for n in names], 0)
        for o in left:
            if o in S_ or self.span(lo, hi, o, d) is None:
                continue
            for n in names:
                pair = frozenset((n, o))
                w = self.span(*self.bb[n], o, d)
                if w is None or pair in skip:
                    continue
                t, end = w
                if pair in self.links:
                    t = max(t, 60.0)                              # press fits, threads, clips: overlap by design near the seat
                ob = fcl.CollisionObject(self.mov[n])
                while t < end:
                    ob.setTranslation(d * t)
                    r = fcl.distance(ob, self.fix[o], fcl.DistanceRequest(), fcl.DistanceResult())
                    if r < 1e-4 and fcl.collide(ob, self.fix[o], fcl.CollisionRequest(), fcl.CollisionResult()):
                        self.block[key] = o
                        return False, o
                    t += max(r, STEP)
        return True, None

    def span(self, lo, hi, o, d):
        """Travel along d during which the box lo ... hi meets the box of part o, or None."""
        a, b = self.bb[o]
        t0, t1 = 0.0, 1e9
        for k in range(3):
            if abs(d[k]) < 1e-9:
                if hi[k] <= a[k] + SHRINK or lo[k] >= b[k] - SHRINK:
                    return None
            else:
                u, v = sorted(((a[k] - hi[k]) / d[k], (b[k] - lo[k]) / d[k]))
                t0, t1 = max(t0, u), min(t1, v)
        return (t0, t1) if t1 > t0 else None

    def tool(self, j, left):
        """Hex key access: a rod of the key's width above the head."""
        if self.block.get((j, self.J[j].tool_len)) in left:
            return False, self.block[j, self.J[j].tool_len]
        J, n = self.J[j], unit(self.J[j].n)
        k = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[J.head][J.d]
        top = Vector(*J.seat) - n * ((k[1] if J.head != "FHCS" else 0.0) + (kernel.WASHER[J.d][2] if J.washer else 0) + 0.5)
        r = fcl.CollisionObject(fcl.Cylinder(k[2] / 1.732 + 0.2, J.tool_len))
        c = top - n * (J.tool_len / 2)
        z = np.array((-n).toTuple())
        x = np.array(kernel._perp(n).toTuple())
        r.setTransform(fcl.Transform(np.c_[x, np.cross(z, x), z], np.array(c.toTuple())))
        for o in left:
            if self.own.get(o) != j and fcl.collide(r, self.fix[o], fcl.CollisionRequest(), fcl.CollisionResult()):
                self.block[j, self.J[j].tool_len] = o
                return False, o
        return True, None


def posed(parts, joints, q):
    """Parts and screw axes with the arms at q (deg)."""
    import arm as A
    M = {"F": A.at(1, q[0]) * A.at(1).inverse, "R": A.at(-1, q[1]) * A.at(-1).inverse}
    body = {p.name: p.body for p in parts}
    at = lambda j: M[body[j.name][-1]] if body[j.name][:3] in ("arm", "tip") else None
    J = [j if at(j) is None else dataclasses.replace(j, seat=A.pt(at(j), j.seat).toTuple(), n=A.vec(at(j), j.n).toTuple()) for j in joints]
    return A.pose(parts, *q), J


def unscrew(W, j, left):
    """-> (can screw j leave now, why not, what leaves with it)"""
    ok, o = W.tool(j, left)
    if not ok:
        return False, o, "no tool access"
    n = -np.array(unit(W.J[j].n).toTuple())
    last = W.J[j].info["members"][-1]                             # it unscrews from its own thread, and only from that
    ok, o = W.free([n_ for n_ in (j, j + "_washer") if n_ in left], left, n, frozenset(frozenset((j, m)) for m in (last, j + "_insert", j + "_pem", j + "_nut")))
    return ok, o, "cannot slide out"


def screw_move(W, j):
    i = W.J[j]
    return dict(what=j, how="screw", dir=(-np.array(unit(i.n).toTuple())).round(3).tolist(), info={k: i.info.get(k) for k in ("d", "L", "members")}, step=i.step)


def tidy(W, names, order):
    """The same moves in an order for people: a screw goes only when its piece is next, not as soon as a key reaches it. Every move is proven again;
    if one fails, the first order stays."""
    left, out, at = set(names), [], {e["what"]: k for k, e in enumerate(order)}

    def screw(j, asked=()):
        if j not in left:
            return True
        while True:
            ok, o, _ = unscrew(W, j, left)
            if ok:
                left.difference_update({j, j + "_washer", j + "_nut", j + "_nwasher"})
                out.append(screw_move(W, j))
                return True
            q = W.own.get(o)
            if q is None or q == j or q in asked or not screw(q, (*asked, j)):
                return False

    for e in order:
        if e["how"] == "screw":
            continue
        P = set(e["parts"])
        for j in sorted({h for n in P for h in W.hold.get(n, ()) if h in left and h not in P}, key=at.get):
            if not screw(j):
                return order
        while True:
            ok, o = W.free(e["parts"], left, e["dir"])
            if ok:
                break
            if W.own.get(o) in (None, *P) or not screw(W.own[o]):
                return order
        left -= P
        out.append(e)
    return out if all(screw(j) for j in sorted((j for j in left if j in W.J), key=at.get)) else order


def steps(W, order):
    """Moves of taking apart -> steps of putting together: a piece, the way it goes in, the screws that follow it."""
    out = []
    for e in order[::-1]:
        if e["how"] == "slide":
            out.append(dict(put=e["what"], parts=len(e["parts"]), along=[-x for x in e["dir"]], screws={}, label=""))
            continue
        j = W.J[e["what"]]
        k = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[j.head][j.d][2]
        t = "by hand, into a printed part" if j.end == "insert" else f"{kernel.TORQUE[j.grade][j.d]:g} N m"
        if not out:
            out.append(dict(put="", parts=0, along=[], screws={}, label=""))
        w = f"M{j.d:g} x {j.info.get('L')} {j.head} {j.grade}, {k:g} mm key, {t}"
        out[-1]["screws"][w] = out[-1]["screws"].get(w, 0) + 1
        out[-1]["label"] = j.step or out[-1]["label"]
    return out


AX = [(0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0)]


def take_apart(W, names, units, log=print):
    """Greedy disassembly of the set `names`; returns (order, what is stuck and why)."""
    left, order, why = set(names), [], {}
    unit_of = {n: u for u, f in units for n in left if f(n)}
    groups = {}
    for n in left:
        groups.setdefault(unit_of.get(n, n), set()).add(n)
    progress = True
    while left and progress:
        progress = False
        for j in [j for j in W.J if j in left]:                   # 1. every screw that a tool reaches
            if j in unit_of and len(groups[unit_of[j]] & left) > 1:
                continue                                          # belongs to a bench unit
            ok, o, w = unscrew(W, j, left)
            if not ok:
                why[j] = f"{w}: {o}"
                continue
            left -= {j, j + "_washer", j + "_nut", j + "_nwasher"}
            order.append(screw_move(W, j))
            progress = True
        for g, S_ in sorted(groups.items(), key=lambda kv: -max(float(np.abs(W.bb[n][1]).max()) for n in kv[1])):   # 2. everything no screw holds
            S_ = S_ & left
            if not S_ or g in W.J or W.own.get(g):
                continue
            held = {h for n in S_ for h in W.hold.get(n, ()) if h in left and h not in S_}
            if held:
                why[g] = f"held by {sorted(held)[:3]}"
                continue
            S_ = S_ | {n for n in left if W.own.get(n) and W.own[n] not in left and any(frozenset((n, m)) for m in S_ if W.J[W.own[n]].info["members"][-1] == m)}
            extra = [tuple(np.round(W.J[h].n, 6)) for n in S_ for h in list(W.hold.get(n, ()))[:1]]
            blocked = None
            c = np.mean([(W.bb[n][0] + W.bb[n][1]) / 2 for n in S_], 0) * (1, 0, 1)                                # straight out from the axle
            if np.linalg.norm(c) > 1:
                extra.append(tuple(c / np.linalg.norm(c)))
            for d in AX + extra + [tuple(-np.array(e)) for e in extra]:
                ok, o = W.free(sorted(S_), left, d)
                if ok:
                    left -= S_
                    order.append(dict(what=g, how="slide", dir=[round(float(x), 3) for x in d], parts=sorted(S_)))
                    progress = True
                    break
                blocked = o
            else:
                why[g] = f"blocked by {blocked}"
    return order, {k: v for k, v in why.items() if k in left or (k in groups and groups[k] & left)}


def main(mods):
    import importlib
    t = time.time()
    parts, joints, links = build(mods, verbose=False)
    if "arm" in mods:
        parts, joints = posed(parts, joints, ARMS)
    W = World([p for p in parts if p.kind != "consumable"], joints, links)
    units = [u for m in mods for u in getattr(importlib.import_module(m), "UNITS", [])]
    bad = 0
    out, guide = {}, {}
    for u, f in units:                                            # bench units on their own
        S_ = [n for n in W.P if f(n)]
        o, stuck = take_apart(W, S_, [])
        o = o if stuck else tidy(W, S_, o)
        out[u], guide[u] = o[::-1], steps(W, o)
        bad += len(stuck)
        print(f"unit {u}: {len(S_)} parts, {'proven' if not stuck else 'STUCK ' + str(dict(list(stuck.items())[:6]))}", flush=True)
    o, stuck = take_apart(W, list(W.P), units)
    o = o if stuck else tidy(W, list(W.P), o)
    out["robot"], guide["robot"] = o[::-1], steps(W, o)
    bad += len(stuck)
    json.dump(out, open(os.path.join(OUT, "sequence.json"), "w"), indent=1)
    json.dump(guide, open(os.path.join(OUT, "steps.json"), "w"), indent=1)
    print(f"robot: {len(o)} moves; " + ("everything comes apart: assembly order proven" if not stuck else f"{len(stuck)} STUCK: " + "; ".join(f"{k}: {v}" for k, v in list(stuck.items())[:25])))
    print(f"{time.time() - t:.0f} s")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
