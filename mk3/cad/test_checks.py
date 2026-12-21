"""Known-answer test of checks.envelope(): good and bad parts around the limits of body and bowls.   python mk3/cad/test_checks.py"""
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
sys.exit(bad != {"bad_deep", "bad_low", "bad_wide", "bad_gap", "bad_disc"})
