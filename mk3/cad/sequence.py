"""
Proof that the robot can be put together: it takes the finished CAD apart, one piece at a time.

A piece may leave only if it can slide out along a straight line (its own axes, +-x, +-y, +-z, or straight out from the axle), or, if no piece can, along
two (off its wall, then out), without touching anything that is still there, and only when no remaining screw, nut or pin holds it. A screw may leave only if a hex key (a
rod of the key's size, `tool_len` long, above its head) reaches it. If nothing is left, the reverse of the order is a proven
assembly order; mk3/out/sequence.json has every move, mk3/out/steps.json the steps for the build guide (piece, direction, screws, key, torque).

What the proof means: along its way out no piece overlaps another one by more than SHRINK + 2 TOL = 0.22 mm. Less than that counts as sliding
contact, not as clearance; clearances are proven by sweep.py. Two parts that hold each other (press fit, thread, clip) already overlap in their seat;
such a pair may overlap as deep as that, 1 mm at most, all the way out: World.fit(). What has to bend (circlip, snap stud) is stuck here unless the
module that draws it says how far it is engaged: "snaps over 3 mm" in the text of the link (at most 8). For so long that pair is not looked at, every
other one is; it is listed in the output as not proven here: that it can bend so far is the matter of its owner's calculation.

Pieces: single parts, or pre-assembled units: `UNITS` in a module (list of (name, function(part name) -> bool)) may group parts that are
built on the bench; each unit is itself proven by the same procedure. What is glued, riveted or pressed to a part, and every press nut and
insert in it, moves with it: the piece "x with glued parts" is a unit of its own. Only where the whole does not come out is the joint made in place
(listed in the output), and where the text of the link says "in place".

    python mk3/cad/sequence.py [module ...]
"""
import dataclasses
import importlib
import json
import re
import sys
import time

import fcl
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface

from assemble import MODULES, build
from base import *
from stamp import commit
from clearance_copy import for_mesh
from tri import tri

TOL = 0.05             # mm: largest distance of the triangles from the real surface (tri.py measures it)
SHRINK = 0.12          # mm: moving parts are shrunk by this, so that faces in contact do not count as collisions; more than 2 TOL
FITS = (SHRINK, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0)                     # mm: overlaps of parts that hold each other, in their seat
STEP = 1.0             # mm

# A 0.12 mm face offset turns a 0.06 mm film inside out. Use smaller
# triangles and a smaller offset whenever the moving part is this thin.
# Preserve at least 0.044 mm of the thinnest layer before mesh error.
LAMINATE = ("flex_guide_", "led_lead_", "flex_cover_", "flex_return")
FILM_TOL, FILM_OFFSET, FILM_STEP = .002, .008, .02


def laminate_pair(n, o):
    return n.startswith(LAMINATE)



BOND = re.compile(r"\bbond|epoxy|acrylic|weld|solder|moulded|silicone|glued|one piece|potted", re.I)     # declared links that are made once and never undone
PRESS = re.compile(r"press fit|pressed in|riveted", re.I)
IN_PLACE = re.compile(r"\bin place\b", re.I)
GLUED = " with glued parts"
UNDO = re.compile(r"removable|cut out", re.I)                                                         # ... but for these, which say how
ARMS = (S.STOW_DEG - 120.0,) * 2       # deg: the robot is put together with the arms swung out, clear of the mast and the console (120 deg: the hub's
                                       # dowels and screws come round on themselves); sweep.py proves the way from there to stowed


def mesh(shape):
    return tri(shape, TOL)


SNAP = re.compile(r"\bsnaps over ([\d.]+) mm")
LATCH = (("latch_F", 1), ("latch_R", -1))                                                            # turned by hand before the drawer moves


def shrunk(V_, F, by=None):
    by = by or SHRINK
    n = np.cross(V_[F[:, 1]] - V_[F[:, 0]], V_[F[:, 2]] - V_[F[:, 0]])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n /= np.maximum(ln, 1e-12)
    # move every vertex so that each of its distinct face planes recedes by `by` (least squares), exact at box corners
    A, b = np.zeros((len(V_), 3, 3)), np.zeros((len(V_), 3))
    w = np.minimum(ln, 1.0)
    for k in range(3):
        np.add.at(A, F[:, k], w[:, :, None] * n[:, :, None] * n[:, None, :])
        np.add.at(b, F[:, k], -by * w * n)
    A += 1e-3 * np.trace(A, axis1=1, axis2=2)[:, None, None] * np.eye(3) + 1e-9 * np.eye(3)
    d = np.linalg.solve(A, b[:, :, None])[:, :, 0]
    return V_ + d * np.minimum(1.0, 3 * by / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9))


def bvh(V_, F):
    m = fcl.BVHModel()
    m.beginModel(len(V_), len(F))
    m.addSubModel(V_, F)
    m.endModel()
    return m


class World:
    def __init__(self, parts, joints, links):
        self.P = {p.name: p for p in parts}
        self.M = {n: tri(for_mesh(p), FILM_TOL) if n.startswith(LAMINATE) else mesh(for_mesh(p)) for n, p in self.P.items()}
        self.fix = {n: fcl.CollisionObject(bvh(*m)) for n, m in self.M.items()}
        self.axes = {}
        self.mov, self.seat = {}, {}                              # (part, shrink) -> mesh; (part, other) -> shrink that frees it in its seat
        self.bb = {n: (m[0].min(0), m[0].max(0)) for n, m in self.M.items()}
        self.links = {frozenset(l[:2]) for l in links}
        self.text = {frozenset(l[:2]): l[2] for l in links if len(l) > 2}
        self.bond = {q for q, t in self.text.items() if BOND.search(t) and not UNDO.search(t)}
        self.firm = {q for q, t in self.text.items() if (q in self.bond or PRESS.search(t)) and not IN_PLACE.search(t)}      # one piece from then on
        self.snap = {q: min(float(SNAP.search(t)[1]), 8.0) for q, t in self.text.items() if SNAP.search(t)}
        self.J = {j.name: j for j in joints}
        self.block = {}
        self.hold, self.own, self.sits = {}, {}, {}               # part -> fasteners that hold it; fastener -> joint; press nut or insert -> part it is pressed into
        for j in joints:
            for x in ("", "_washer", "_nut", "_nwasher", "_insert", "_pem"):
                if j.name + x in self.P:
                    self.own[j.name + x] = j.name
                    if x in ("_insert", "_pem"):
                        self.sits[j.name + x] = j.info["members"][-1]
            for m in set(j.info["members"]):
                self.hold.setdefault(m, set()).add(j.name)

    def bent(self, names, left, dirs):
        """Way out in two straight moves: (first direction, how far, second direction) or None."""
        for d in dirs:
            if self.free(names, left, d)[0]:
                continue                                          # held by a screw, not by its shape
            self.block, reach = {}, 1e9
            L = set(left)
            while not self.free(names, L, d)[0]:                  # the nearest of the parts in this direction
                reach = min(reach, self.last[2])
                L.discard(self.last[1])
            for t in (np.array((0.95, 0.85, 0.75, 0.5, 0.25)) * reach).tolist() if reach > 2 * STEP else ():
                for e in dirs:
                    if abs(np.dot(d, e)) < 0.9 and self.free(names, left, e, off=np.array(d) * t)[0]:
                        self.block = {}
                        return d, t, e
        self.block = {}
        return None

    def small(self, n, by=SHRINK):
        """Mesh of part n with every face set back by `by`."""
        if (n, by) not in self.mov:
            self.mov[n, by] = bvh(shrunk(*self.M[n], by), self.M[n][1])
        return self.mov[n, by]

    def place(self, n, V_):
        """Part n has moved: its mesh has the points V_ now."""
        F = self.M[n][1]
        self.M[n], self.fix[n], self.bb[n] = (V_, F), fcl.CollisionObject(bvh(V_, F)), (V_.min(0), V_.max(0))
        self.mov = {k: v for k, v in self.mov.items() if k[0] != n}
        self.seat = {k: v for k, v in self.seat.items() if n not in k}
        self.block = {}

    def fit(self, n, o):
        """Two parts that hold each other may overlap where they sit (press fit, thread, clip): the least shrink of n that clears o there, or None.
        On its way out n has to pass o with that same shrink, so a bearing slides out of its bore but not through the wall."""
        if (n, o) not in self.seat:
            offsets = (FILM_OFFSET,) if laminate_pair(n,o) else FITS
            self.seat[n, o] = next((s for s in offsets if not fcl.collide(fcl.CollisionObject(self.small(n, s)), self.fix[o], fcl.CollisionRequest(), fcl.CollisionResult())), None)
        return self.seat[n, o]

    def free(self, names, left, d, skip=frozenset(), off=(0.0, 0.0, 0.0), far=1e9):
        """True if the set `names` can translate along d until it is outside everything in `left`. The set moves on by its distance from the nearest
        surface, or by STEP where it slides along one, so nothing is jumped over but what is thinner than STEP together with the moving part.
        Pairs in skip or with a declared link may overlap as much as they do in their seat, see fit(). far: only so many mm, then it may turn off (off of the next call)."""
        d, off = np.array(d, float), np.array(off, float)
        key = (frozenset(names), tuple(d.round(6)), skip if isinstance(skip, frozenset) else frozenset(skip), tuple(off.round(3)), far)
        if self.block.get(key) in left:                           # what blocked it is still there
            return False, self.block[key]
        S_ = set(names)
        lo, hi = np.min([self.bb[n][0] for n in names], 0) + off, np.max([self.bb[n][1] for n in names], 0) + off
        films = any(n.startswith(LAMINATE) for n in names)
        for o in left:
            margin = FILM_OFFSET if films else SHRINK
            if o in S_ or self.span(lo, hi, o, d, margin) is None:
                continue
            for n in names:
                pair = frozenset((n, o))
                fine = laminate_pair(n, o)
                offset = FILM_OFFSET if fine else SHRINK
                w = self.span(self.bb[n][0] + off, self.bb[n][1] + off, o, d, offset)
                if w is None:
                    continue
                t, end = w[0], min(w[1], far)
                t = max(t, self.snap.get(pair, 0.0) - float(np.linalg.norm(off)))
                s = offset if pair in self.snap else self.fit(n, o) if pair in self.links or pair in skip else offset
                if s is None:
                    self.block[key], self.last = o, (n, o, 0.0, "film contact unresolved in the seat" if fine else "overlap deeper than 1 mm in the seat")
                    return False, o
                ob = fcl.CollisionObject(self.small(n, s))
                while t < end:
                    ob.setTranslation(off + d * t)
                    r = fcl.distance(ob, self.fix[o], fcl.DistanceRequest(), fcl.DistanceResult())
                    if r < 1e-4 and fcl.collide(ob, self.fix[o], fcl.CollisionRequest(), fcl.CollisionResult()):
                        self.block[key], self.last = o, (n, o, t, f"may overlap {s:g} mm" if pair in self.links or pair in skip else "")
                        return False, o
                    t += max(r, FILM_STEP if fine else STEP)
        return True, None

    def ways(self, n):
        """Directions that the shape of part n suggests: axes of its cylinders and normals of its flat faces, largest first."""
        if n not in self.axes:
            A = [np.array(self.P[n].spec["way"], float)] if "way" in self.P[n].spec else []        # its owner's hint; tried like any other direction
            for f in sorted(self.P[n].shape.Faces(), key=lambda f: -f.Area())[:60]:
                k = f.geomType()
                if k == "PLANE":
                    v = f.normalAt()
                elif k == "CYLINDER":
                    v = BRepAdaptor_Surface(f.wrapped).Cylinder().Axis().Direction()
                    v = Vector(v.X(), v.Y(), v.Z())
                else:
                    continue
                v = np.array(v.toTuple())
                if all(abs(v @ a) < 0.9999 for a in A):
                    A.append(v)
            self.axes[n] = [tuple(np.round(a, 6)) for a in A[:10]]
        return self.axes[n]

    def explain(self, names, left, dirs):
        """Why a piece is stuck: the direction with the fewest parts in the way, and where it meets each of them."""
        best = None
        for d in dirs:
            L, hits = set(left), []
            while len(hits) < (len(best[1]) if best else 9):
                self.block = {}
                if self.free(names, L, d)[0]:
                    break
                hits.append(self.last)
                L.discard(self.last[1])
            else:
                continue
            best = d, hits
        self.block = {}
        if best is None:
            return f"9 or more parts in the way in each of {len(dirs)} directions"
        d, hits = best
        return f"along {(np.round(d, 2) + 0.0).tolist()}: " + (", ".join(self.meets(d, *h) for h in hits) or "free, but a screw can not be undone")

    def meets(self, d, n, o, t, w):
        c, by = fcl.CollisionResult(), float(re.search(r"overlap ([\d.]+) mm", w)[1]) if w.startswith("may") else FILM_OFFSET if laminate_pair(n,o) else SHRINK
        ob = fcl.CollisionObject(self.small(n, by))
        ob.setTranslation(np.array(d, float) * t)
        fcl.collide(ob, self.fix[o], fcl.CollisionRequest(num_max_contacts=2000, enable_contact=True), c)
        at = np.array([q.pos for q in c.contacts]).reshape(-1, 3).mean(0) if c.contacts else np.zeros(3)
        return f"after {t:.1f} mm {n} meets {o} near ({at[0]:.0f}, {at[1]:.0f}, {at[2]:.0f})" + (f" [{w}]" if w else "")

    def span(self, lo, hi, o, d, margin=SHRINK):
        """Travel along d during which the box lo ... hi meets the box of part o, or None."""
        a, b = self.bb[o]
        t0, t1 = 0.0, 1e9
        for k in range(3):
            if abs(d[k]) < 1e-9:
                if hi[k] <= a[k] + margin or lo[k] >= b[k] - margin:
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


WINDOW = re.compile(r"ring_screw_\w+").fullmatch      # in the windows of the ring between the drives
IN_BOX = re.compile(r"latch_screw_\w+").fullmatch     # inside a drawer, which is open at the top


def way_out(W, j, left):
    """Screw j with its washer along its own axis, in a WINDOW or IN_BOX only out of its threads and then sideways or up -> (ok, what is in the way)"""
    n, last = -np.array(unit(W.J[j].n).toTuple()), W.J[j].info["members"][-1]          # it unscrews from its own thread, and only from that
    own, skip = [q for q in (j, j + "_washer") if q in left], frozenset(frozenset((j, m)) for m in (last, j + "_insert", j + "_pem", j + "_nut"))
    ok, o = W.free(own, left, n, skip)
    if not ok and (WINDOW(j) or IN_BOX(j)):
        far, r = W.J[j].L + .5, np.array([W.J[j].seat[0], 0.0, W.J[j].seat[2]]) if WINDOW(j) else np.array([0.0, 0.0, 1.0])
        ok, o = W.free(own, left, n, skip, far=far)
        if ok:
            ok, o = W.free(own, left, r / np.linalg.norm(r), skip, off=n * far)
    return ok, o


def unscrew(W, j, left):
    """-> (can screw j leave now, what is in the way, why)"""
    ok, o = W.tool(j, left)
    if not ok:
        return False, o, "no tool access"
    ok, o = way_out(W, j, left)
    return ok, o, "cannot slide out"


def torque(W, j):
    """N m, or None by hand (heat-set insert). A head on a plastic part must not press it with more than P_PRINT: that, not the screw, sets the torque there."""
    if j.end == "insert":
        return None
    T, d, first = j.T or kernel.TORQUE[j.grade][j.d], j.d, W.P.get(j.info["members"][0])
    if first is not None and first.kind != "cots" and kernel.RHO[first.rho] < 1.6e-6:
        import body
        D = kernel.WASHER[d][1] if j.washer else {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[j.head][d][0]
        T = min(T, .2 * d * body.P_PRINT * math.pi / 4 * (D ** 2 - kernel.CLEAR[d] ** 2) / 1e3)
    return float(f"{T:.2g}")


def steps(W, order):
    """Moves of taking apart -> steps of putting together: a piece, the way it goes in, the screws that follow it."""
    out = []
    for e in order[::-1]:
        if e["how"] == "slide":
            out.append(dict(put=e["what"], parts=len(e["parts"]), along=[-x for x in e["dir"]], screws={}, label="", **({"then": [[-x for x in e["first"][0]], e["first"][1]]} if "first" in e else {})))
            continue
        j = W.J[e["what"]]
        k = {"SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[j.head][j.d][2]
        T = torque(W, j)
        t = "by hand, into a printed part" if T is None else f"{T:g} N m"
        if j.name.startswith("pack_m4_"):
            from body import pack_clamp_note
            t = pack_clamp_note()
        if not out:
            out.append(dict(put="", parts=0, along=[], screws={}, label=""))
        w = f"M{j.d:g} x {W.P[j.name].spec['L']:g} {j.head} {j.grade}{' with washer' if j.washer else ''}, {k:g} mm key, {t}"
        out[-1]["screws"][w] = out[-1]["screws"].get(w, 0) + 1
        out[-1]["label"] = j.step or out[-1]["label"]
    return out


AX = [(0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0)]


# Three units are built on the bench: the axle (both drives with the ring between them, on it the mast box with mast and bays) and two halves, each a side plate with the arm that is bolted to it.
# The axle and the frame go on the right half, then the left one closes it. A unit may hold other units.
_half = lambda s, t, n: re.compile(rf"plate_{s}|panel_bush\d_{t}|arm_(ring|act)_{t}|arm_(stop_(post|cup)|detent_pin)_{n}\d|arm_trunnion_{n}|(arm_(hub|tube|tip|detent_plunger)|tip_\w+|skate_\w+|omni_\w+)_{t}\d?").fullmatch


def _spine(n):
    import body
    return bool(body._mast(n) or re.fullmatch(r"mast_box|mast_pin_\w+|drive_ring|ring_shim|drive_[LR]|bay_[FR]|(eth_switch|servo_if)(_p\d)?", n))


HALVES = [("right half", _half("R", "F", "R")), ("left half", _half("L", "R", "F")), ("axle", re.compile(r"drive_ring|ring_shim|drive_[LR]").fullmatch), ("axle with mast and bays", _spine),
          ("front bay", re.compile(r"bay_F|eth_switch(_p\d)?|servo_if(_p\d)?").fullmatch),
          *[(f"hub core {s}", re.compile(rf"(snout|hub|bearing\d|shim\d|circlip|vring)_{s}").fullmatch) for s in "LR"]]
STAGES = [r"right half", r"axle with mast and bays", r"belly_pan|deck", r"left half", r"arm_journal_\w", None, r"battery pack \w", r"hub core \w", r"shaft_\w", r"hemisphere \w",
          r"belt panel \w|led_\w+_[LR]|rim_strip_\w|seam\w+|console|bay_lid|.*drawer.*", r"plug_\w", r"cap_\w|white_ring\w+"]                          # order of building; None: all the rest


def stage(n):
    n = n.removesuffix(GLUED)
    return next((k for k, r in enumerate(STAGES) if r and re.fullmatch(r, n)), STAGES.index(None))


def half_stage(n):
    """On the bench: the plate or the largest part first, small parts last."""
    return next((k for k, r in enumerate((r"plate_\w|drive_ring", r"arm_(ring|act)_\w|drive_\w")) if re.fullmatch(r, n.removesuffix(GLUED))), 2)


def closed(W, f):
    """Parts chosen by f, every fastener that joins only those, and every press nut and insert that sits in one of them."""
    S_ = {n for n in W.P if f(n)}
    return S_ | {n for n, j in W.own.items() if set(W.J[j].info["members"]) <= S_ or W.sits.get(n) in S_}


def take_apart(W, names, units=(), rank=lambda n: 0, glue=False, made=None, late=None):
    """Disassembly of the set `names`; units: [(name, set of parts)] that move as one piece; pieces of the highest rank go first. A screw is
    undone only when its piece is next. Bonded parts stay together; glue=True: the first assembly read backwards, a bond is made on the bench if
    the whole comes out, else in place. Returns (moves, {what is stuck: why}); writes {piece made of glued parts: its parts} into `made`, the bonds made in place into `late`."""
    left, order, why, tried, made, late, split = set(names), [], {}, {}, {} if made is None else made, set() if late is None else late, False
    home = {n: u for u, S_ in units for n in S_ if n in left}
    G = {}
    for n in left:
        if n in home or n not in W.own:
            G.setdefault(home.get(n, n), set()).add(n)
    for q in () if glue else sorted(map(sorted, W.bond)):
        a, b = (next((g for g, S_ in G.items() if n in S_), None) for n in q)
        if a and b and a != b:
            G[a] |= G.pop(b)

    def clusters(whole):
        """{piece: its groups}: what is firmly joined goes as one piece, called after its first and largest part."""
        C = {g: {g} for g in G}
        for q in sorted(map(sorted, W.firm)) if glue and whole else ():
            a, b = (next((c for c, H in C.items() if any(n in G[g] for g in H)), None) for n in q)
            if a and b and a != b:
                a, b = sorted((a, b), key=lambda g: (rank(g), -max(float(np.prod(W.bb[n][1] - W.bb[n][0])) for n in G[g]), g))
                C[a] |= C.pop(b)
        return C

    def parts_of(H):
        S_ = set().union(*(G[g] for g in H))
        return S_ if len(H) == 1 else S_ | {n for n in left if n in W.own and set(W.J[W.own[n]].info["members"]) <= S_}

    def screw(j, L, mv, asked=()):
        """Undoes screw j, and first the screws that are in its way."""
        while j in L:
            if j in home:
                return f"{j} is inside {home[j]}"
            ok, o, w = unscrew(W, j, L)
            if ok:
                L.difference_update({j, j + "_washer", j + "_nut", j + "_nwasher"})
                i = W.J[j]
                mv.append(dict(what=j, how="screw", dir=(-np.array(unit(i.n).toTuple())).round(3).tolist(), info={k: i.info.get(k) for k in ("d", "L", "members")}, step=i.step))
                break
            q = W.own.get(o)
            if q not in L or q == j or q in asked or screw(q, L, mv, (*asked, j)):
                return f"{j}: {w}: {o}"
        return None

    def piece(g, H, bend=False):
        L, mv, S_ = set(left), [], parts_of(H)

        def goes(L, moves, **how):
            name = g if len(H) == 1 else g + GLUED
            made.update({name: S_} if len(H) > 1 else {})
            late.update(tuple(sorted(q)) for q in W.firm if split and len(q & S_) == 1 and q <= left)
            left.intersection_update(L - S_)
            order.extend([*moves, dict(what=name, how="slide", **how, parts=sorted(S_))])
            for h in H:
                del G[h]
        for j in sorted(h for n in S_ for h in W.hold.get(n, ()) if h in L and h not in S_):
            w = screw(j, L, mv)
            if w:
                return w
        S_ |= {n for n in L if W.own.get(n) and W.own[n] not in L and W.J[W.own[n]].info["members"][-1] in S_}                 # inserts and press nuts
        c = np.mean([(W.bb[n][0] + W.bb[n][1]) / 2 for n in S_], 0) * (1, 0, 1)                                                # straight out from the axle
        extra = [tuple(np.round(W.J[h].n, 6)) for n in S_ for h in list(W.hold.get(n, ()))[:1]] + ([tuple(c / np.linalg.norm(c))] if np.linalg.norm(c) > 1 else [])
        o = None
        big = max(S_, key=lambda n: float(np.prod(W.bb[n][1] - W.bb[n][0])))
        extra += W.ways(big)
        dirs = list(dict.fromkeys(AX + extra + [tuple(-np.array(e)) for e in extra]))
        tried[g] = sorted(S_), dirs
        for d in dirs:
            L1, m1 = set(L), list(mv)
            while True:
                ok, o = W.free(sorted(S_), L1, d)
                if ok:
                    goes(L1, m1, dir=[round(float(x), 3) + 0.0 for x in d])
                    return None
                if W.own.get(o) not in L1 or W.own[o] in S_ or screw(W.own[o], L1, m1):
                    break                                         # a screw in the way may go first, anything else has to wait
        w = W.bent(sorted(S_), L, dirs) if bend else None
        if w:
            goes(L, mv, dir=[round(float(x), 3) + 0.0 for x in w[2]], first=[[round(float(x), 3) + 0.0 for x in w[0]], round(w[1], 1)])
            return None
        return f"blocked by {o}"

    side = lambda H: int(np.sign(round(np.mean([W.bb[n][0][1] + W.bb[n][1][1] for g in H for n in G[g]]))))
    far = lambda H: max(float(np.abs(W.bb[n][1]).max()) for g in H for n in G[g])
    last = 1

    def turn(whole):
        """The next piece leaves, straight or, if none can, along two lines -> True"""
        nonlocal last, split
        C = clusters(whole)
        if whole and len(C) in (1, len(G)):
            return False                                          # nothing joined is left, or it is alone on the bench: the single parts are next
        split = glue and not whole and 1 < len(clusters(True)) < len(G)
        wait = {g for g in C if rank(g) == 0} if any(map(rank, C)) else set()              # what the others are fixed to: it stays until nothing else can go
        about = {g: (rank(g), side(H), far(H)) for g, H in C.items()}
        for r, _, s in sorted({(about[g][0], about[g][1] == last, about[g][1]) for g in set(C) - wait}, reverse=True):
            gone = False
            for g in sorted((g for g in C if about[g][:2] == (r, s)), key=lambda g: (-about[g][2], g)):
                why[g] = piece(g, C[g])
                gone |= why[g] is None
            if gone:
                last = s                                          # back to the highest rank that is left, and stay on this side as long as something goes there
                return True
        for g in sorted(set(C) - wait, key=lambda g: (-rank(g), len(parts_of(C[g])), g)):
            if why[g].startswith("blocked") and (len(C[g]) > 1 or not whole) and piece(g, C[g], True) is None:
                return True
        for g in sorted(wait):
            why[g] = piece(g, C[g], True)
            if why[g] is None:
                return True
        return False
    while G and (glue and turn(True) or turn(False)):
        pass
    for j in sorted(j for j in left if j in W.J and j not in home):
        screw(j, left, order)
    for g in G:
        if why[g].startswith("blocked"):
            why[g] = W.explain(tried[g][0], left, tried[g][1])
    return order, {g: why[g] for g in G} | ({} if G else {n: "left over" for n in left})


def unlatch(W, name, sg):
    """Opens the lock of a drawer: knob, shaft and crank turn by 90 deg, the crank draws the two bolts in -> [problems]"""
    import body as B
    t_ = name[-1]
    c, turn = np.array([0, sg * B.Y_KNOB, B.Z_KNOB]), [n for n in (name, "latch_shaft_" + t_, "latch_crank_" + t_, *(q for q in W.P if q.startswith("knob_screw_" + t_))) if n in W.P]
    ball = "latch_ball_" + t_                                      # its spring lets it go back
    slide = {f"latch_bolt{i}_{t_}": sg * (1, -1)[i] for i in (0, 1) if f"latch_bolt{i}_{t_}" in W.P}

    def pose(a):
        t, d = math.radians(sg * a), B.R_CRANK * (1 - math.cos(math.radians(a)))
        R = np.array([[1, 0, 0], [0, math.cos(t), -math.sin(t)], [0, math.sin(t), math.cos(t)]])
        return {n: (R, c - R @ c) for n in turn} | {n: (np.eye(3), np.array([0, -m * d, 0])) for n, m in slide.items()}
    for a in range(0, 91, 5):
        q = pose(a)
        at = {n: fcl.CollisionObject(W.small(n), fcl.Transform(*m)) for n, m in q.items()}
        hit = next(((n, o) for n in q for o in W.P if o not in (n, ball) and (o not in q or n < o and not {n, o} <= {*turn}) and
                    fcl.collide(at[n], at.get(o) or W.fix[o], fcl.CollisionRequest(), fcl.CollisionResult())), None)
        if hit:
            return [f"{hit[0]} with the knob turned by {a} deg touches {hit[1]}"]
    for n, (R, d) in q.items():
        W.place(n, W.M[n][0] @ R.T + d)
    return []


def bought_together(W):
    """Boards with their posts, terminals with their levers, treads on their cores: name_p0, name_levers ... go with the part `name`."""
    S_ = {}
    for n in W.P:
        m = re.fullmatch(r"(.+)_(p\d|levers|blade)", n) or re.fullmatch(r"(skate)_tread(_\w+)", n) or re.fullmatch(r"(omni)_rollers(_\w+)", n)
        o = m and (m[1] if m[1] in W.P else {"skate": "skate_core", "omni": "omni_plates"}.get(m[1], "") + m[2])
        if o in W.P:
            S_.setdefault(o, {o}).add(n)
    return [(o, S_[o].__contains__) for o in sorted(S_)]


def prove(mods, log=print, known=None):
    """-> World, {unit: (parts, inner units, moves of taking it apart, {stuck: why})}; the last one is "robot". `known`: the units of an earlier proof of the same build."""
    parts, joints, links = build(mods, verbose=False)
    if "arm" in mods:
        parts, joints = posed(parts, joints, ARMS)
    W = World([p for p in parts if p.kind != "consumable"], joints, links)
    W.loose = [p for p in parts if p.kind == "consumable"]
    small = bought_together(W)
    units = [(u, closed(W, f)) for u, f in [u for m in mods for u in getattr(importlib.import_module(m), "UNITS", [])] + HALVES + small]
    units = sorted(((u, S_) for u, S_ in units if S_), key=lambda q: len(q[1]))
    out = {}
    turn = [w for n, sg in LATCH if n in W.P for w in unlatch(W, n, sg)]                    # also on the bench: shut, the bolts reach out through the walls
    if known:
        return W, known
    asis = {u for u, _ in small if all(W.P[n].kind == "cots" for n in closed(W, dict(small)[u])) or "assembled" in str(W.P[u].spec.get("process"))}
    log(f"taken as delivered, not proven: {len(asis)} bought items of several parts", flush=True)
    if W.snap:
        log(f"not proven here, {len(W.snap)} pairs that snap in: " + "; ".join(sorted({re.sub(r"\d+", "#", " / ".join(sorted(q))) + f" over {g:g} mm" for q, g in W.snap.items()})), flush=True)
    late = set()

    def solve(u, S_, inner, rank):
        made = {}
        o, stuck = take_apart(W, S_, inner, rank, True, made, late)                        # a bond is made once, in the smallest unit with both parts
        for v, T in made.items():                                                         # the glued piece: its own unit, before the one it goes into
            solve(v, T, [q for q in inner if q[1] < T], half_stage)
        out[u] = S_, inner + [(v, T) for v, T in made.items()], o, stuck
        if stuck or u not in dict(small) and not u.endswith(GLUED):
            log(f"{u}: {len(S_)} parts, {len(o)} moves, " + ("proven" if not stuck else f"{len(stuck)} STUCK: " + "; ".join(f"{k}: {v}" for k, v in list(stuck.items()))), flush=True)
    for k, (u, S_) in enumerate([*units, ("robot", set(W.P))]):                           # bench units on their own, then what they make up
        if u in asis:
            out[u] = S_, [], [], {}
            continue
        solve(u, S_, [q for q in units[:k] if q[1] < S_ and not any(q[1] < r[1] < S_ for r in units)], stage if u == "robot" else half_stage)
    out["robot"][3].update({f"latch {i}": w for i, w in enumerate(turn)})
    log(f"{sum(u.endswith(GLUED) for u in out)} pieces with glued, riveted or pressed parts, which move as one", flush=True)
    log(f"glued or pressed in place, because the whole does not come out, {len(late)} joints: " + "; ".join(sorted({re.sub(r"\d+", "#", " / ".join(q)) for q in late})), flush=True)
    return W, out


def write(W, U):
    bad = sum(len(u[3]) for u in U.values())
    os.makedirs(OUT, exist_ok=True)
    for f, g in (("sequence.json", lambda o: o[::-1]), ("steps.json", lambda o: steps(W, o))):
        json.dump(dict(commit=commit(), stuck=bad, units={u: g(o) for u, (_, _, o, _) in U.items()}), open(os.path.join(OUT, f), "w"), indent=1)
    return bad


def main(mods):
    t = time.time()
    bad = write(*prove(mods))
    print("everything comes apart: assembly order proven" if not bad else f"{bad} pieces stuck")
    print(f"{time.time() - t:.0f} s")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or MODULES) else 0)
