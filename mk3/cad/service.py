"""
Proof of the service jobs: with the robot complete, undo only the screws named here and slide the named pieces out.

    python mk3/cad/service.py            # table and mk3/out/service.json; exits non-zero if a job is not possible as written

Same rules as sequence.py: a key must reach every screw (here with KEY mm of straight shank, so that the hand stays outside the robot), nothing
that is still in place may be touched, and no remaining screw may hold the piece. Jobs start from the complete robot; the steps of a job
build on each other. What opens by hand (quarter-turn latches, plugs) is a step without screws. The tip jobs are done with the arms unfolded (POSED).
"""
import dataclasses
import importlib
import json
import re
import sys
import time

import fcl
import numpy as np

import arm as A
import body as B
from assemble import MODULES, build
from base import *
from sequence import AX, World, bvh, shrunk

KEY = 180.0
X_, Y_, Z_ = (1, 0, 0), (0, 1, 0), (0, 0, 1)
neg = lambda d: tuple(-x for x in d)

# whole wheel with its bearings on the snout: everything of the wheel module on one side but the actuator and its own screws
_wheel = r"(snout|shaft|hub|bearing\d|shim\d|circlip|vring|disc|star|edge_ring|web\d|shell\d|side_pad\d|crown_pad\d|white_ring\d)_L|(edge|rim|disc|hub)_L\d+"
_pack = r"(pack_floor|pack_frame|pack_window|holder_in|holder_out|cells|strips_in|strips_out|bms|pack_fuse)_L|pack_m3_L\d+"
_wheel_off = [("cap with the white ring", r"cap_L\d", r"cap_L|white_ring\d_L", Y_), ("foam plug", None, r"plug_L", Y_), ("wheel with hub and snout", r"(shaft|snout)_L\d", _wheel, Y_)]
# job: [(piece, screws to undo, parts that leave together, direction or None = any axis)]; regular expressions on part names
JOBS = {
    "wheel off": _wheel_off,
    "battery pack out": _wheel_off + [("pack", r"pack_m5_L\d+", _pack, Y_)],
    "front tip: change both skate wheels": [("outer wheel", r"tip_end_screw_F0", r"skate_(cap|core|tread)_F0", Y_), ("inner wheel", r"tip_end_screw_F1", r"skate_(cap|core|tread)_F1", neg(Y_))],
    "rear tip: change both omni-wheels": [("outer wheel", r"tip_end_screw_R0|omni_screw_R0\d", r"omni_(plates|rollers)_R0", neg(Y_)),
                                          ("inner wheel", r"tip_end_screw_R1|omni_screw_R1\d", r"omni_(plates|rollers)_R1", Y_)],
    "computer drawer out": [("drawer", None, "UNIT:computer drawer", X_)],
    "user drawer out": [("drawer", None, "UNIT:user drawer", neg(X_))],
}
POSED = {k: (20.0, 20.0) for k in JOBS if " tip" in k}
LATCH = {"computer drawer out": ("latch_F", 1), "user drawer out": ("latch_R", -1)}                  # a quarter turn by hand opens it


def units():
    return {u: f for m in MODULES for u, f in getattr(importlib.import_module(m), "UNITS", [])}


def posed(parts, joints, q):
    """Parts and screw axes with the arms at q (deg)."""
    M = {"F": A.at(1, q[0]) * A.at(1).inverse, "R": A.at(-1, q[1]) * A.at(-1).inverse}
    body = {p.name: p.body for p in parts}
    at = lambda j: M[body[j.name][-1]] if body[j.name][:3] in ("arm", "tip") else None
    J = [j if at(j) is None else dataclasses.replace(j, seat=A.pt(at(j), j.seat).toTuple(), n=A.vec(at(j), j.n).toTuple()) for j in joints]
    return A.pose(parts, *q), J


def unlatch(W, name, sg):
    """Turns a latch by 90 deg about its knob, whichever way is free (its own wall apart, in which it turns) -> [problems]"""
    c, wall = np.array([0, sg * B.Y_KNOB, B.Z_KNOB]), {name, "drawer_face_" + name[-1]}
    why = []
    for way in (1, -1):
        for a in range(0, 91, 5):
            t = math.radians(way * a)
            R = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
            ob = fcl.CollisionObject(W.mov[name], fcl.Transform(R, c - R @ c))
            hit = next((o for o in W.P if o not in wall and fcl.collide(ob, W.fix[o], fcl.CollisionRequest(), fcl.CollisionResult())), None)
            if hit:
                why.append(f"{name} turned {way * a} deg touches {hit}")
                break
        else:
            v, f = W.M[name]
            v = (v - c) @ R.T + c
            W.M[name], W.fix[name], W.mov[name], W.bb[name] = (v, f), fcl.CollisionObject(bvh(v, f)), bvh(shrunk(v, f), f), (v.min(0), v.max(0))
            return []
    return why


def match(rx, names, U):
    if rx is None:
        return set()
    f = U[rx[5:]] if rx.startswith("UNIT:") else re.compile(rx).fullmatch
    return {n for n in names if f(n)}


def job(W, steps, U):
    """-> (screws undone, [problems], [(piece, direction, number of parts)])"""
    left, bad, done, n = set(W.P), [], [], 0
    for piece, screws, parts, d in steps:
        for j in sorted(match(screws, [j for j in W.J if j in left], U)):
            W.J[j].tool_len = max(W.J[j].tool_len, KEY)
            ok, o = W.tool(j, left)
            if not ok:
                bad.append(f"{piece}: no straight key to {j}: {o}")
            last, ax = W.J[j].info["members"][-1], -np.array(unit(W.J[j].n).toTuple())
            own = [q for q in (j, j + "_washer") if q in left]
            ok, o = W.free(own, left, ax, {frozenset((j, m)) for m in (last, j + "_insert", j + "_pem", j + "_nut")})
            if not ok:
                bad.append(f"{piece}: {j} cannot leave: {o}")
            left -= {*own, j + "_nut", j + "_nwasher"}
            n += 1
        S_ = match(parts, left, U)
        S_ |= {q for q in left if W.own.get(q) and q != W.own[q] and W.own[q] not in left and W.J[W.own[q]].info["members"][-1] in S_}      # inserts, press nuts
        if not S_:
            bad.append(f"{piece}: no part matches {parts}")
            continue
        S_ |= {q for q in left if W.own.get(q) and W.own[q] in S_}
        held = sorted({h for q in S_ for h in W.hold.get(q, ()) if h in left and h not in S_})
        if held:
            bad.append(f"{piece}: still held by {held[:6]}")
        why = {}
        for e in ([d] if d else AX):
            ok, o = W.free(sorted(S_), left, e)
            if ok:
                done.append((piece, e, len(S_)))
                break
            why[str(e)] = o
        else:
            bad.append(f"{piece}: blocked by {why}")
        left -= S_
    return n, bad, done


def main():
    t = time.time()
    parts, joints, links = build(verbose=False)
    parts = [p for p in parts if p.kind != "consumable"]
    U, out, nbad, last, W = units(), {}, 0, None, None
    for k, steps in sorted(JOBS.items(), key=lambda q: q[0] in POSED):
        q = POSED.get(k)
        if W is None or q != last:
            if q:
                parts, joints = posed(parts, joints, q)
            W, last = World(parts, joints, links), q
        first = unlatch(W, *LATCH[k]) if k in LATCH else []
        n, bad, done = job(W, steps, U)
        bad = first + bad
        nbad += len(bad)
        out[k] = dict(screws=n, steps=[dict(piece=p, direction=[float(x) for x in d], parts=q) for p, d, q in done], problems=bad)
        print(f"{k}: {n} screws, " + (", then ".join(f"{p} ({q} parts) along {d}" for p, d, q in done) if not bad else "NOT POSSIBLE\n   " + "\n   ".join(bad)), flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(out, open(os.path.join(OUT, "service.json"), "w"), indent=1)
    print(f"{len(JOBS)} jobs, {nbad} problems, {time.time() - t:.0f} s")
    return nbad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
