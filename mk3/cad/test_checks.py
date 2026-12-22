"""Known-answer tests of checks.py: envelope with good and bad parts around the limits of body and bowls; interference on a ring of
repeated parts with two misplaced copies, which must not pass for their neighbours; the filter by triangulated surfaces on nested, slightly
overlapping, closely fitting, thin and large round parts; the error that tri.py claims.   python mk3/cad/test_checks.py"""
import sys

import numpy as np

import checks as C
import iface as I
from base import *
from tri import surface, tri


def P(n,s,body="base",kind="custom",sub="body"): return Part(n,s,body,"alu",rho="al",kind=kind,spec=dict(sub=sub))
arc=lambda y0,y1,r0,r1: tube(r0,r1,(0,y0,0),(0,y1,0)).intersect(box(-400,400,-400,400,-400,-120))
T=[P("ok_pack",arc(66,144,130,230)),P("ok_pack_r",arc(-144,-66,130,230)),P("ok_belly",box(-100,100,-50,50,-181,-150)),P("ok_through",box(-10,10,40,100,-150,-140)),
   P("bad_deep",arc(66,148,130,240)),P("bad_low",box(-100,100,-50,50,-190,-150)),P("bad_wide",arc(66,144,130,250)),P("bad_gap",box(-10,10,60,70,-60,-50)),
   P("ok_head",cyl(4,(100,60,-100),(100,69,-100)),kind="fastener"),P("ok_disc",tube(40,240,(0,150.1,0),(0,156,0)),"wheelL",sub="wheel"),P("bad_disc",tube(40,240,(0,148,0),(0,156,0)),"wheelL",sub="wheel"),P("ok_shell",tube(249.5,270,(0,68,0),(0,110,0)),"wheelL",sub="wheel")]
r=C.envelope(T); bad={n for n, w in r if "keep-out" not in w}
print("PASS" if bad=={"bad_deep","bad_low","bad_wide","bad_gap","bad_disc"} else "FAIL", bad)

# ten blocks per side on a rim that they just clear; right side = left side turned over about x
rim = lambda k: tube(200, 210, (0, 70, 0), (0, 100, 0)).intersect(box(150, 260, 60, 110, -40, 40)).rotate(Vector(0, 0, 0), Vector(0, 1, 0), 36.0 * k)
blk = lambda dr: box(210.5 - dr, 225, 75, 95, -15, 15).cut(box(200, 226, 90, 96, 5, 16))
W = []
for s, name in ((1, "L"), (-1, "R")):
    over = (lambda q: q) if s > 0 else (lambda q: q.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180))
    for k in range(10):
        dr = 1.0 if (s, k) == (1, 4) else 0.0                      # one block pushed 1 mm inward into its rim segment
        b, off = blk(dr), 29.0 if (s, k) == (-1, 7) else 0.0       # one block turned 29 deg out of place, into the next one
        W += [P(f"rim{k}_{name}", over(rim(k)), "wheel" + name, sub="wheel"), P(f"blk{k}_{name}", over(b.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 36.0 * k + off)), "wheel" + name, sub="wheel")]
quick, full = C.interference(W, set()), C.interference(W, set(), full=True)
names = {frozenset(x[:2]) for x in quick}
ok2 = quick == full and frozenset(("rim4_L", "blk4_L")) in names and len(names) >= 2 and all(n == frozenset(("rim4_L", "blk4_L")) or "blk7_R" in n for n in names)
print("PASS" if ok2 else "FAIL", "interference:", quick)
same = C.Congruent(W)
for i, a in enumerate(W):
    for b in W[i + 1:]:
        if a.name[3] == b.name[3] and a.body == b.body:
            same(a, b, lambda: 0)
print(f"20 rim-block pairs solved as {len(same.memo)} (3 expected: in place, pushed in, turned)")
ok3 = len(same.memo) == 3

# ---- filter by surfaces: (a, b, overlap in mm3 or None); quick and full must agree with the known answer
hollow, inner = box(0, 60, 0, 60, 0, 60).cut(box(10, 50, 10, 50, 10, 50)), box(20, 40, 20, 40, 20, 40)
two = compound([box(-90, -80, 0, 10, 0, 10), inner])                                                         # only its second solid is nested
ball = sphere(300, (0, 0, 0))
cap_ = lambda h: h * h * math.pi * (3 * 300 - h) / 3                                                         # volume of a ball's cap of height h
CASES = {
    "part nested in solid material": (box(0, 60, 0, 60, 0, 60), inner, 8000.0),
    "part in a closed hollow box": (hollow, inner, None),
    "pair of blocks, one nested": (box(0, 60, 0, 60, 0, 60), two, 8000.0),
    "0.05 mm overlap of two blocks": (box(0, 20, 0, 20, 0, 20), box(19.95, 40, 0, 20, 0, 20), 20.0),
    "pin 9.9 in a hole 10": (box(0, 40, 0, 20, 0, 40).cut(cyl(5.0, (20, -1, 20), (20, 21, 20))), cyl(4.95, (20, 0, 20), (20, 20, 20)), None),
    "pin 10.1 in a hole 10": (box(0, 40, 0, 20, 0, 40).cut(cyl(5.0, (20, -1, 20), (20, 21, 20))), cyl(5.05, (20, 0, 20), (20, 20, 20)), math.pi * (5.05 ** 2 - 25) * 20),
    "two 0.2 mm sheets crossing": (box(-50, 50, -50, 50, -.1, .1), box(-.1, .1, -50, 50, -50, 50), 4.0),
    "ball R 300, plate 0.2 mm inside it": (ball, box(299.8, 305, -40, 40, -40, 40), cap_(0.2)),
    "ball R 300, plate 0.2 mm off": (ball, box(300.2, 305, -40, 40, -40, 40), None),
}
ok4 = True
for n, (a, b, v) in CASES.items():
    Q = [P("a", a), P("b", b)]
    q, f = C.interference(Q, set()), C.interference(Q, set(), full=True)
    skipped = C.Apart()(*Q, C.bb(a), C.bb(b)) if C.hit(C.bb(a), C.bb(b)) else True
    good = q == f and (not q if v is None else len(q) == 1 and abs(q[0][2] - v) < .02 * v + .02 and not skipped)
    ok4 &= good
    print("PASS" if good else "FAIL", n + ":", q[0][2] if q else "no overlap", f"(expected {'none' if v is None else round(v, 2)}; {'settled by the filter' if skipped else 'solved exactly'})")
far = (box(0, 10, 0, 10, 0, 10), box(10.5, 20, 0, 10, 0, 10).fuse(box(0, 20, 0, 10, 15, 20)))                     # boxes overlap, parts 0.5 mm apart
ok4 &= C.Apart()(P("a", far[0]), P("b", far[1]), C.bb(far[0]), C.bb(far[1]))

# ---- floating: two parts that touch only each other do not count as held
Q = [P("frame", box(0, 50, 0, 50, 0, 5)), P("post", box(0, 5, 0, 5, 5, 20)), P("lost0", box(30, 35, 0, 5, 10, 20)), P("lost1", box(35.2, 40, 0, 5, 10, 20)), P("linked", box(60, 65, 0, 5, 0, 5))]
r = C.floating(Q, {frozenset(("linked", "frame"))})
ok6 = len(r) == 1 and set(r[0][2:]) == {"lost0", "lost1"}
print("PASS" if ok6 else "FAIL", "floating:", r)

# ---- tri.py: true error on surfaces whose distance is known
ok5 = True
W3 = np.random.default_rng(1).dirichlet((1, 1, 1), 60)                                                         # 60 points of every triangle


def worst(V, F, d):
    """Largest distance of the triangles of the round face (corners on it, not on an end) from the real surface."""
    T3 = V[F]
    T3 = T3[(np.abs(d(T3)) < 1e-3).all(1) & (np.ptp(T3[..., 2], 1) > 1e-6)]
    return d(np.einsum("kj,ijl->ikl", W3, T3)).max()


for n, s, d in (("ball R 300", ball, lambda c: 300 - np.linalg.norm(c, axis=-1)), ("cylinder R 300", cyl(300, (0, 0, 0), (0, 0, 40)), lambda c: 300 - np.hypot(c[..., 0], c[..., 1]))):
    v, f = s.copy().tessellate(.05, .2)
    old = worst(np.array([q.toTuple() for q in v]), np.array(f), d)
    V, F, err = surface(s, .05)
    e, V2F = worst(V, F, d), tri(s, .05)
    good = e <= err and worst(*V2F, d) <= .05
    ok5 &= bool(good)
    print("PASS" if good else "FAIL", f"{n}: surface() {e:.4f} mm off, claimed {err:.4f}; tri(0.05) {worst(*V2F, d):.4f}; CadQuery's tessellate(0.05) {old:.2f}")
sys.exit(bad != {"bad_deep", "bad_low", "bad_wide", "bad_gap", "bad_disc"} or not (ok2 and ok3 and ok4 and ok5 and ok6))
