"""Body module (early version: plates only, outline subject to weight relief away from the axle and the arm pivots)."""
from base import *
import iface as I


def outline():
    a = [(S.PIVOT_X + 66 * math.cos(math.radians(t)), 66 * math.sin(math.radians(t))) for t in range(-60, 61, 12)]
    return hull2d(a + [(-x, z) for x, z in a] + [(sx * 196, -180) for sx in (1, -1)] + [(sx * 90, 80) for sx in (1, -1)])


def build():
    P = []
    for s, y0, y1 in (("L", I.PL_IN, I.PL_OUT), ("R", -I.PL_OUT, -I.PL_IN)):
        P.append(Part(f"plate_{s}", extrude_xz(outline(), y0, y1), "base", "alu", rho="al",
                      spec=dict(material="6061-T6 plate 5 mm", process="waterjet or laser cut, drill, tap, countersink", finish="clear anodise")))
    return dict(parts=P, joints=[], links=[("plate_L", "plate_R", "early version")], cutouts={})
