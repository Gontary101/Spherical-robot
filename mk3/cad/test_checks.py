"""Known-answer tests of checks.py: envelope with good and bad parts around the limits of body and bowls; interference on a ring of
repeated parts with two misplaced copies, which must not pass for their neighbours.   python mk3/cad/test_checks.py"""
import sys

import checks as C
import iface as I
from base import *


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
sys.exit(bad != {"bad_deep", "bad_low", "bad_wide", "bad_gap", "bad_disc"} or not ok2 or len(same.memo) != 3)
