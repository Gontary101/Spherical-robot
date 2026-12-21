"""
Wheel module: the same parts on both sides (the right wheel is the left one turned 180 deg about the x axis, so nothing is handed).

Stack on the plate, from inside: RS04, plate, snout flange, one set of 10 x M4 on PCD 106 (5 countersunk ones keep the actuator on the
plate, 5 also hold the snout: undo those and the whole wheel comes off as one piece). The snout carries the hub on two 6910; the drive
shaft (one piece, full-floating like a truck half-axle) goes in from outside through the snout: 9 x M5 into the actuator output through three
kidney slots, 6 x M5 into the hub. Because the shaft is bolted at both ends before the snout screws are tightened, it centres the
snout on the actuator: no fit between plate, snout and actuator is needed.
"""
from base import *
import iface as I

# ---- hub core, |y|
Y0 = I.PL_OUT                          # 65
FL_T, FL_R = 6.0, 59.0                 # snout flange
Y_SH = 74.0                            # snout shoulder
SHIM = 0.5                             # nominal shim, one behind the inner bearing (hub against shaft), one under the circlip (play)
BRG = dict(d=50.0, D=72.0, B=12.0, C=14900.0, C0=11200.0)
Y_B1 = Y_SH + SHIM                     # 74.5 inner bearing
Y_B2 = 155.0                           # outer bearing
Y_CIR = Y_B2 + BRG["B"] + SHIM         # circlip, 2 thick
Y_SN = Y_CIR + 4.0                     # snout end
SPIG = 1.5                             # depth of the shaft flange's pilot in the hub
Y_HUB = Y_SN + 0.8 + SPIG              # hub outer face = drive flange face
R_BORE = 22.5                          # snout bore: the heads on PCD 36 (r 22.25) pass
SH_D, SH_BORE = 23.0, 12.0
SH_FL, SH_FO = 4.0, 3.5                # shaft flanges, inner and outer: the same M5 x 10 fits both
R_PCD_HUB, R_HUB_END = 40.5, 45.5      # 6 x M5 hub screws
SLOT_W = 9.4
Y_OUT = I.DRIVE_O + 25.5               # 60.5 actuator output face
SPOKE_A = 10.0                         # hub screw angle (between spoke holes)

SPEC = {
    "snout": dict(material="7075-T6 bar", process="CNC turn, 10 holes, mill the 5 lobes", finish="hard anodise 25 um (sealing face r 40-48 left as turned)", price=95.0,
                  fit="bearing seats 50 g6 (stationary inner rings slide on)", note="circlip groove 47 x 2.15"),
    "shaft": dict(material="7075-T6 bar 95 mm", process="CNC turn, mill 3 kidney slots, drill", finish="clear anodise", price=110.0, fit="pilot 72 g6 in the hub bore, dowel holes 6 H7"),
    "bearing": dict(pn="6910-2RS (NTN 6910LLU, 50 x 72 x 12)", supplier="bearing trade", price=18.0, verified=True, url="https://uk.rs-online.com/web/p/ball-bearings/0148823",
                    source="NTN/RS data: 50 x 72 x 12, C 14.9 kN, C0 11.2 kN, da max 55.5, Da max 68, 0.132 kg"),
    "hub": dict(material="7075-T6 bar 100 mm", process="CNC turn from both ends, drill 36 + 6", finish="clear anodise, bearing seats masked", price=120.0, fit="bearing seats 72 P7"),
    "circlip": dict(pn="DIN 471 circlip 50 x 2", supplier="Zoro / Wuerth", price=0.8, verified=True, source="groove 47 x 2.15; McMaster lists the ring's thrust capacity"),
    "shim": dict(pn="DIN 988 PS 50 x 62 x 0.5 (assortment 0.1 ... 0.5)", supplier="Zoro / Huyett PS-050062", price=0.6, verified=True, source="DIN 988 size table"),
    "vring": dict(pn="SKF 75 VA R (V-ring, NBR)", supplier="RS 267-3851", price=6.3, verified=True, url="https://uk.rs-online.com/web/p/seals/2673851",
                  source="RS: 67 ID, 73 OD, 11 wide, free; for shafts 73-78"),
}


def P3(r, deg, y):
    """Point of the left side at radius r, angle deg measured like base.rs04_* (from +x, right-handed about +y)."""
    return polar((0, y, 0), (0, 1, 0), (1, 0, 0), r, deg)


def rev(pts):
    return revolve_y(pts)


# ------------------------------------------------------------------------------------------------ hub core parts (left side)
def snout():
    s = rev([(R_BORE, Y0), (FL_R, Y0), (FL_R, Y0 + FL_T), (29.5, Y0 + FL_T), (27.5, Y0 + FL_T + 2.0), (27.5, Y_SH), (25.0, Y_SH), (25.0, Y_CIR),
             (23.5, Y_CIR), (23.5, Y_CIR + 2.15), (25.0, Y_CIR + 2.15), (25.0, Y_SN - 0.8), (24.2, Y_SN), (R_BORE, Y_SN)])
    for d in RS04_FRONT[1::2]:                                     # five lobes: the countersunk screws stay reachable
        s = s.cut(cyl(8.0, P3(56.0, d, Y0 - 1), P3(56.0, d, Y0 + FL_T + 1)), cyl(8.0, P3(64.0, d, Y0 - 1), P3(64.0, d, Y0 + FL_T + 1)))
    return solid(s)


def shaft():
    yi, yo = Y_OUT + SH_FL, Y_HUB
    r = SH_D / 2
    prof = [(0, Y_OUT), (22.0, Y_OUT), (22.0, yi), (r + 2.0, yi), (r + 0.6, yi + 0.6), (r, yi + 2.0), (r, yo - 3.8), (r + 0.5, yo - 2.3), (r + 1.8, yo - SPIG), (35.98, yo - SPIG),
            (35.98, yo), (R_HUB_END - 0.5, yo), (R_HUB_END - 0.5, yo + SH_FO), (0, yo + SH_FO)]
    s = rev(prof).cut(cyl(SH_BORE / 2, (0, Y_OUT - 1, 0), (0, yo - 14.0, 0)))
    for d in RS04_PINS:
        s = s.cut(cyl(3.01, P3(17.93, d, Y_OUT - 1), P3(17.93, d, Y_OUT + SH_FL + 0.5)))
    for c in (-165.0, -45.0, 75.0):                                # the 9 screws stand in 3 groups of 3, the dowels between them
        for d in np_lin(c - 30.0, c + 30.0, 7):
            s = s.cut(cyl(SLOT_W / 2, P3(18.0, d, yo - 3), P3(18.0, d, yo + SH_FO + 1)))
        pts = [P3(18.0 + sg * SLOT_W / 2, d, yo - 3) for sg, ds in ((1, np_lin(c - 30, c + 30, 13)), (-1, np_lin(c + 30, c - 30, 13))) for d in ds]
        s = s.cut(extrude_xz([(p.x, p.z) for p in pts], yo - 3, yo + SH_FO + 1))
    return solid(s)


def np_lin(a, b, n):
    return [a + (b - a) * k / (n - 1) for k in range(n)]


def bearing(y):
    r0, r1, B = BRG["d"] / 2, BRG["D"] / 2, BRG["B"]
    return rev([(r0, y), (28.2, y), (28.2, y + 0.4), (33.0, y + 0.4), (33.0, y), (r1, y), (r1, y + B), (33.0, y + B), (33.0, y + B - 0.4), (28.2, y + B - 0.4), (28.2, y + B), (r0, y + B)])


def circlip():
    s = rev([(23.6, Y_CIR), (28.2, Y_CIR), (28.2, Y_CIR + 2.0), (23.6, Y_CIR + 2.0)])
    return solid(s.cut(box(-4.0, 4.0, Y_CIR - 1, Y_CIR + 3, 20, 30)).fuse(*[tube(1.25, 3.0, (sx * 6.2, Y_CIR, 26.6), (sx * 6.2, Y_CIR + 2, 26.6)) for sx in (1, -1)]))


def vring():
    y = Y0 + FL_T
    return rev([(39.0, y + 9.0), (45.0, y + 9.0), (45.0, y + 4.6), (43.6, y + 4.0), (46.6, y + 0.3), (46.2, y + 0.05), (45.4, y + 0.05), (41.6, y + 4.0), (39.0, y + 3.2)])


def hub():
    """Hub shell (flanges for the spokes: pending the outline)."""
    y1, y2 = Y_B1 + BRG["B"], Y_B2
    prof = [(36.0, Y0 + FL_T + 1.0), (39.0, Y0 + FL_T + 1.0), (39.0, y1 + 1.0), (37.0, y1 + 4.0), (37.0, y2 - 4.0), (39.5, y2 - 1.0), (39.5, Y_HUB - 12.0), (R_HUB_END, Y_HUB - 9.0),
            (R_HUB_END, Y_HUB), (36.0, Y_HUB), (36.0, y2), (34.2, y2), (34.2, y1), (36.0, y1)]
    return rev(prof)


# ------------------------------------------------------------------------------------------------ assembly
def build():
    P, J, L = [], [], []
    for sg, s in ((1, "L"), (-1, "R")):
        body = "wheel" + s
        T = (lambda q: q) if sg > 0 else (lambda q: q.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180))
        t = (lambda p: tuple(p.toTuple())) if sg > 0 else (lambda p: (p.x, -p.y, -p.z))
        n_in = (0, -sg, 0)

        def add(name, shape, key, bd=body, render="alu", rho=None, mass=None, kind="custom", **kw):
            P.append(Part(f"{name}_{s}", T(shape), bd, render, rho=rho, mass=mass, kind=kind, spec={**SPEC.get(key, {}), **kw}))

        P.append(rs04(f"drive_{s}", (0, sg * I.DRIVE_O, 0), (0, sg, 0), I.DRIVE_X[sg]))
        add("snout", snout(), "snout", bd="base", rho="al7075")
        add("shaft", shaft(), "shaft", rho="al7075")
        add("hub", hub(), "hub", rho="al7075")
        for k, y in ((0, Y_B1), (1, Y_B2)):
            add(f"bearing{k}", bearing(y), "bearing", render="steel", mass=0.132, kind="cots")
            L += [(f"bearing{k}_{s}", f"hub_{s}", "press fit 72 P7 (outer ring turns: heat the hub to 100 C)"), (f"bearing{k}_{s}", f"snout_{s}", "slip fit 50 g6")]
        for k, y in ((0, Y_SH), (1, Y_CIR - SHIM)):
            add(f"shim{k}", tube(25.05, 31.0, (0, y, 0), (0, y + SHIM, 0)), "shim", bd="base", render="steel", mass=0.0044, kind="cots")
            L += [(f"shim{k}_{s}", f"snout_{s}", "on the snout"), (f"shim{k}_{s}", f"bearing{k}_{s}", "against the inner ring")]
        add("circlip", circlip(), "circlip", bd="base", render="steel", mass=0.0102, kind="cots")
        L += [(f"circlip_{s}", f"snout_{s}", "in its groove"), (f"circlip_{s}", f"shim1_{s}", "contact")]
        add("vring", vring(), "vring", render="rubber", mass=0.0125, kind="cots")
        L += [(f"vring_{s}", f"hub_{s}", "stretched on 78 mm"), (f"vring_{s}", f"snout_{s}", "lip on the flange")]

        for k, d in enumerate(RS04_FRONT):
            if k % 2:
                J.append(Joint(f"act_{s}{k}", 4, t(P3(53.0, d, Y0)), n_in, [f"plate_{s}", f"drive_{s}"], head="FHCS", grade="8.8", max_engage=6.0, tool_len=60, step="W1 actuator to plate"))
            else:
                J.append(Joint(f"snout_{s}{k}", 4, t(P3(53.0, d, Y0 + FL_T)), n_in, [f"snout_{s}", f"plate_{s}", f"drive_{s}"], grade="8.8", max_engage=6.0, L=16, tool_len=130, step="W5 snout (last, after the shaft)"))
        for k, d in enumerate(RS04_OUT):
            J.append(Joint(f"shaft_{s}{k}", 5, t(P3(18.0, d, Y_OUT + SH_FL)), n_in, [f"shaft_{s}", f"drive_{s}"], grade="10.9", max_engage=6.5, L=10, tool_len=140, step="W3 shaft to actuator"))
        for k in range(6):
            J.append(Joint(f"hub_{s}{k}", 5, t(P3(R_PCD_HUB, SPOKE_A + 60.0 * k, Y_HUB + SH_FO)), n_in, [f"shaft_{s}", f"hub_{s}"], grade="10.9", L=10, step="W4 shaft to hub"))
    cut = {f"plate_{s}": [cyl(25.5, (0, sg * (I.PL_IN - 1), 0), (0, sg * (I.PL_OUT + 1), 0))] for sg, s in ((1, "L"), (-1, "R"))}
    return dict(parts=P, joints=J, links=L, cutouts=cut)


UNITS = []
