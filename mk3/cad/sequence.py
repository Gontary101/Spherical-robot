"""
Proof that the robot can be put together: it takes the finished CAD apart, one piece at a time.

A piece may leave only if it can slide out along a straight line (its own screw axis, or +-x, +-y, +-z) without touching
anything that is still there, and only when no remaining screw, nut or pin holds it. A screw may leave only if a hex key (a
rod of the key's size, `tool_len` long, above its head) reaches it. If nothing is left, the reverse of the order is a proven
assembly order; mk3/out/sequence.json has it, with the tools, for the build guide.

Pieces: single parts, or pre-assembled units: `UNITS` in a module (list of (name, function(part name) -> bool)) may group parts that are
built on the bench; each unit is itself proven by the same procedure.

    python mk3/cad/sequence.py [module ...]
"""
import json
import sys
import time

import fcl
import numpy as np

from assemble import MODULES, build
from base import *

SHRINK = 0.16          # mm: moving parts are shrunk by this, so that faces in contact do not count as collisions
STEP = 3.0


def mesh(shape, tol=0.05, ang=0.2):
    v, f = shape.tessellate(tol, ang)
    V_, F = np.array([p.toTuple() for p in v]), np.array(f)
    key = np.round(V_ / 1e-3).astype(np.int64)
    _, i, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    V_, F = V_[i], inv.reshape(-1)[F]
    return V_, F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]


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
        self.hold, self.own = {}, {}                              # part -> fasteners that hold it; fastener -> joint
        for j in joints:
            for x in ("", "_washer", "_nut", "_nwasher", "_insert", "_pem"):
                if j.name + x in self.P:
                    self.own[j.name + x] = j.name
            for m in set(j.info["members"]):
                self.hold.setdefault(m, set()).add(j.name)

    def free(self, names, left, d, skip=frozenset()):
        """True if the set `names` can translate along d until it is outside everything in `left`."""
        d = np.array(d, float)
        lo, hi = np.min([self.bb[n][0] for n in names], 0), np.max([self.bb[n][1] for n in names], 0)
        others = [n for n in left if n not in names]
        L = 0.0
        cand = []
        for o in others:                                          # swept boxes first
            a, b = self.bb[o]
            t0, t1 = 0.0, 1e9
            for k in range(3):
                if abs(d[k]) < 1e-9:
                    if hi[k] <= a[k] + SHRINK or lo[k] >= b[k] - SHRINK:
                        t1 = -1
                else:
                    u, v = sorted(((a[k] - hi[k]) / d[k], (b[k] - lo[k]) / d[k]))
                    t0, t1 = max(t0, u), min(t1, v)
            if t1 > t0:
                cand.append(o)
                L = max(L, t1)
        if not cand:
            return True, None
        req = fcl.CollisionRequest()
        objs = [(n, fcl.CollisionObject(self.mov[n])) for n in names]
        steps = np.unique(np.r_[0.0, 0.5, 1.0, 2.0, np.arange(STEP, min(L, 700.0) + STEP, STEP)])
        for t in steps:
            for n, ob in objs:
                ob.setTranslation(d * t)
                a0, b0 = self.bb[n][0] + d * t, self.bb[n][1] + d * t
                for o in cand:
                    if (b0 < self.bb[o][0]).any() or (a0 > self.bb[o][1]).any() or frozenset((n, o)) in skip:
                        continue
                    if frozenset((n, o)) in self.links and t < 60:
                        continue                                  # press fits, threads, clips: overlap by design near the seat
                    if fcl.collide(ob, self.fix[o], req, fcl.CollisionResult()):
                        return False, o
        return True, None

    def tool(self, j, left):
        """Hex key access: a rod of the key's width above the head."""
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
                return False, o
        return True, None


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
            ok, o = W.tool(j, left)
            if not ok:
                why[j] = f"no tool access: {o}"
                continue
            own = [n for n in (j, j + "_washer") if n in left]
            n = np.array(unit(W.J[j].n).toTuple())
            last = W.J[j].info["members"][-1]                     # it unscrews from its own thread, and only from that
            thread = {frozenset((j, m)) for m in (last, j + "_insert", j + "_pem", j + "_nut")}
            ok, o = W.free(own, left, -n, thread)
            if not ok:
                why[j] = f"cannot slide out: {o}"
                continue
            left -= set(own)
            for x in ("_nut", "_nwasher"):
                left.discard(j + x)
            order.append(dict(what=j, how="screw", dir=(-n).round(3).tolist(), info={k: W.J[j].info.get(k) for k in ("d", "L", "members")}, step=W.J[j].step))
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
    W = World([p for p in parts if p.kind != "consumable"], joints, links)
    units = [u for m in mods for u in getattr(importlib.import_module(m), "UNITS", [])]
    bad = 0
    out = {}
    for u, f in units:                                            # bench units on their own
        S_ = [n for n in W.P if f(n)]
        o, stuck = take_apart(W, S_, [])
        out[u] = o[::-1]
        bad += len(stuck)
        print(f"unit {u}: {len(S_)} parts, {'proven' if not stuck else 'STUCK ' + str(dict(list(stuck.items())[:6]))}", flush=True)
    o, stuck = take_apart(W, list(W.P), units)
    out["robot"] = o[::-1]
    bad += len(stuck)
    json.dump(out, open(os.path.join(OUT, "sequence.json"), "w"), indent=1)
    print(f"robot: {len(o)} moves; " + ("everything comes apart: assembly order proven" if not stuck else f"{len(stuck)} STUCK: " + "; ".join(f"{k}: {v}" for k, v in list(stuck.items())[:25])))
    print(f"{time.time() - t:.0f} s")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
