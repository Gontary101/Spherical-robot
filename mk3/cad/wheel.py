"""
Wheel module: the same parts on both sides (the right wheel is the left one turned 180 deg about the x axis, so nothing is handed; only the
tread pads are mirrored prints, so that the chevrons point the same way on both wheels).

Taking a wheel off: 5 cap screws (2.5 mm key), foam plug, 5 disc screws and 6 hub screws (4 mm key, 150 mm long); the hemisphere slides off
over the hub, which stays on its bearings. For the actuator the hub goes too: 9 shaft screws (4 mm key) and 5 snout screws (3 mm key) instead of
the 11, and the whole wheel comes off as one piece.

Core, from inside: RS04, plate, snout flange, one set of 10 x M4 on PCD 106 (5 countersunk ones keep the actuator on the plate, 5 also hold the
snout). The snout carries the hub on three 6910, two of them side by side at the inner end: every force on the sphere points at the robot's
centre and loads that end twice as much. The drive shaft (one piece, full-floating like a truck half-axle) goes in from outside through the
snout: 9 x M5 into the actuator output through three kidney slots, 6 x M5 through star and shaft flange into the hub. Because the shaft is bolted
at both ends before the snout screws are tightened, it centres the snout on the actuator: no fit between plate, snout and actuator is needed.

Wheel: an open bowl. A flat disc (|y| 151) and a dished star of ten straps from the hub's end meet at the rim: ten flat triangles, all in
tension or compression, each with a printed lattice web that keeps its two straps from buckling. Ten identical printed PA11 segments, bonded,
make the hemisphere: a closed box section from the free edge (|y| 72) to the disc, a single skin from there to the cap. A laser-cut ring
stiffens the free edge and locks the crown pads.
Everything repeats every 36 deg. Tread: 10 crown pads (cellular, the only suspension) and 10 side pads, held without glue: the crown pads
by two dovetail ribs that hook under lips and are locked by the edge ring, the side pads by snap studs and the white ring; behind the cap a removable EPP plug.
"""
import functools

import shapely
import shapely.affinity

import iface as I
from snout_joint import SnoutJoint
from base import *

RHO["epp20"], RHO["pa11"] = 0.02e-6, 1.05e-6

# ---- hub core, |y|
Y0 = I.PL_OUT                          # 65
FL_T, FL_R = 6.0, 59.0                 # snout flange
SNOUT = SnoutJoint(length=16, flange=FL_T, plate=I.PL_OUT - I.PL_IN, max_engage=6.0, torque=2.9)
Y_SH = 74.0                            # snout shoulder
SHIM = 0.5                             # nominal shim, one behind the inner bearings (hub against shaft), one under the circlip (play)
BRG = dict(d=50.0, D=72.0, B=12.0, C=14900.0, C0=11200.0)
Y_B1 = Y_SH + SHIM                     # 74.5 inner pair of bearings, 24 wide
Y_B2 = 189.0                           # outer bearing
Y_CIR = Y_B2 + BRG["B"] + SHIM         # circlip, 2 thick
Y_SN = Y_CIR + 4.0                     # snout end
SPIG = 1.5                             # depth of the shaft flange's pilot in the hub
T_AL, T_DISC = 3.0, 3.0                # laser-cut parts: star and edge ring, flat disc
Y_HUB = Y_SN + 0.8 + SPIG              # 207.8 hub outer face: drive flange, then the star
R_BORE = 22.5                          # snout bore: the heads on PCD 36 (r 22.25) pass
SH_D, SH_BORE = 24.0, 17.0            # through bore, tangent shoulder fillets, same coupling faces
R_INPUT, R_OUTPUT = 1.25, 1.0
SH_FL, SH_FO = 5.6, 3.5                # shaft flanges, inner and outer
Y_STAR = Y_HUB + SH_FO                 # inner face of the star: outside the shaft flange, so that the hemisphere comes off without the shaft
R_PCD_HUB, R_HUB_END = 40.5, 45.5      # 6 x M5 hub screws
SLOT_W = 9.4
Y_OUT = I.DRIVE_O + 25.5               # 60.5 actuator output face
Y_D = 151.0                            # inner face of the flat disc: 1 mm more than BOWL_GAP asks, for its deflection
SCREW_A = 10.0                         # hub screw angle
R_FLA, T_HF = 57.9, 6.5                           # hub flange for the flat disc (nothing of the wheel outside r 58 below |y| 150)

SPEC = {
    "snout": dict(material="7075-T6 bar", process="CNC turn, 5 holes", finish="hard anodise 25 um (sealing face r 40-48 left as turned)", price=85.0,
                  fit="bearing seats 50 g6 (stationary inner rings slide on), square to the flange face within 0.03 mm; best turned in one set-up", note="circlip groove 47 x 2.15"),
    "shaft": dict(material="7075-T6 bar 95 mm", process="CNC turn, through bore 17, blend roots R1.25 at actuator and R1 at hub, mill 3 kidney slots, drill; outer 2 mm of the star's seat rounded with R 30 (0.06 mm), as the star bends there", finish="clear anodise", price=110.0, fit="pilot 72 g6 in the hub bore, dowel holes 6 H7; pilot square to the face at the actuator within 0.03 mm and coaxial with the dowels' circle within 0.05 mm"),
    "bearing": dict(pn="6910-2RS (NTN 6910LLU, 50 x 72 x 12)", supplier="bearing trade", price=18.0, verified=True, url="https://uk.rs-online.com/web/p/ball-bearings/0148823",
                    source="NTN/RS data: 50 x 72 x 12, C 14.9 kN, C0 11.2 kN, da max 55.5, Da max 68, 0.132 kg"),
    "hub": dict(material="7075-T6 bar 120 mm", process="CNC turn from both ends, mill 5 lobes, tap 6 + 5 x M5", finish="clear anodise, bearing seats masked", price=120.0, fit="bearing seats 72 P7, coaxial within 0.03 mm (two set-ups); faces for disc and star square to them within 0.05 mm"),
    "shell": dict(material="PA11, HP 3D High Reusability PA 11, black", process="multi jet fusion (HP Jet Fusion 5200, 380 x 284 x 380 mm) by a print service, box 152 x 201 x 190 mm; blow the powder out of the root's channel from seam to seam", finish="bead-blasted, dyed black", price=190.0,
                  source="HP data sheet 4AA7-0715; price is an estimate", tool="ratchet strap 25 mm x 3 m, soft (shell ring, while the adhesive sets)",
                  note="see PRINTING.md; bonded to its neighbours with toughened acrylic over 10 ... 13 mm tongues; weigh all ten, heavy ones opposite each other; repair: saw one segment out, bond a new one in"),
    "edge_ring": dict(material="6061-T6 sheet 3 mm", process="laser cut, countersink 20 on the outside, 30 on the inside", finish="deburred", price=27.0, note="cut from one 550 x 550 sheet"),
    "stop_strip": dict(material="TPU 85A filament, black (rho 1.18)", process="FDM flat, solid, face down on a smooth sheet, studs up", finish="as printed", price=0.3,
                       note="ten per wheel on the edge ring: three snap studs each and 3M 300LSE tape (9472LE, 0.13 mm) under them. A guard: in a hard tilted drop the wheel's edge touches the side plate with it. "
                            "Look at it after such a drop; pull a torn one off, press a new one in"),
    "disc": dict(material="7075-T6 sheet 3 mm", process="waterjet", finish="deburred", price=48.0),
    "star": dict(material="7075-T6 sheet 3 mm", process="waterjet, 20 bends of 17 deg over a 30 mm radius (10 t; ask the shop for a trial piece, T6 cracks on tight radii)", finish="deburred", price=60.0),
    "web": dict(material="PA12 filament, natural (Fiberlogy Nylon PA12)", process="FDM on its side, 4 lines of 0.4", finish="as printed", price=0.4),
    "white_ring": dict(material="PA12 filament, natural white", process="FDM, 5 per wheel, finish the cap countersinks through the PA12", finish="as printed", price=0.7),
    "cap": dict(material="polycarbonate, 1.0 mm finished wall, 420 x 420 blank, smoke or black", process="dry 3 h at 120 C, form over the printed mould at 185 C, check wall with gauge, trim, countersink five holes through the white ring in assembly", finish="matt", price=16.0,
                note="mould: 4 printed quarters, shared by both wheels (US$ 10 in the price)"),
    "plug": dict(material="EPP foam 20 g/l (1.3 lb/ft3), 3 layers of 50 mm sheet", process="hot-wire cut, bonded with contact adhesive", finish="-", price=14.0,
                 source="JSP ARPRO at 20 g/l, ASTM D3575: 100 / 162 / 310 kPa at 25 / 50 / 75 %"),
    "side_pad": dict(material="TPU 85A filament, black (rho 1.18)", process="FDM flat on its back (developed shape), 0.45 mm lines, blocks 2 walls + 10 % gyroid; stretches < 3 % when pressed on", finish="as printed", price=2.2),
    "crown_pad": dict(material="TPU 85A filament, black (rho 1.18)", process="FDM standing on its outer edge (cells upright), struts 4 lines of 0.45; blocks 4 walls + 25 % gyroid", finish="as printed", price=2.6),
    "circlip": dict(pn="DIN 471 circlip 50 x 2", supplier="Zoro / Wuerth", price=0.8, verified=True, source="DIN 471 table (Aspen Fasteners): made for a shaft of 50 mm, free 45.8, groove 47 x 2.15, 38 kN; lugs of 2.5 mm for pliers",
                    note="open it to 50.5 mm, just enough for the 50 mm seat, and use it once: opened that far it is close to its yield, as every ring to DIN 471"),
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
    s = rev([(23.5, Y0), (FL_R, Y0), (FL_R, Y0 + FL_T), (29.5, Y0 + FL_T), (27.5, Y0 + FL_T + 2.0), (27.5, Y_SH), (25.0, Y_SH), (25.0, Y_CIR),
             (23.5, Y_CIR), (23.5, Y_CIR + 2.15), (25.0, Y_CIR + 2.15), (25.0, Y_SN - 0.8), (24.2, Y_SN), (R_BORE, Y_SN), (R_BORE, Y0 + 9.0), (23.5, Y0 + 8.0)])          # wider where the shaft's screw heads turn
    return solid(s)


def shaft():
    yi, yo = Y_OUT + SH_FL, Y_STAR + T_AL - 0.5
    ya, r = Y_HUB - SPIG, SH_D / 2
    # Put material at greater radius. The root blends stop before the head circle
    # (13.75) and the inner edge of the kidney slots (13.30), respectively.
    g = (cq.Workplane("XY").moveTo(SH_BORE / 2, Y_OUT)
         .lineTo(22.0, Y_OUT).lineTo(22.0, yi).lineTo(r + R_INPUT, yi)
         .radiusArc((r, yi + R_INPUT), R_INPUT).lineTo(r, ya - R_OUTPUT)
         .radiusArc((r + R_OUTPUT, ya), R_OUTPUT).lineTo(35.98, ya)
         .lineTo(35.98, Y_HUB).lineTo(R_HUB_END, Y_HUB).lineTo(R_HUB_END, Y_STAR)
         .lineTo(35.98, Y_STAR).lineTo(35.98, yo - .5).lineTo(35.48, yo)
         .lineTo(SH_BORE / 2, yo).close())
    s = g.revolve(360, (0, 0), (0, 1)).val()
    for d in RS04_PINS:
        s = s.cut(cyl(3.01, P3(17.93, d, Y_OUT - 1), P3(17.93, d, Y_OUT + SH_FL + 0.5)))
    for c in (-165.0, -45.0, 75.0):                                # the 9 screws stand in 3 groups of 3, the dowels between them
        for d in np_lin(c - 30.0, c + 30.0, 7):
            s = s.cut(cyl(SLOT_W / 2, P3(18.0, d, ya - 1), P3(18.0, d, yo + 1)))
        pts = [P3(18.0 + sg * SLOT_W / 2, d, 0) for sg, ds in ((1, np_lin(c - 30, c + 30, 13)), (-1, np_lin(c + 30, c - 30, 13))) for d in ds]
        s = s.cut(extrude_xz([(p.x, p.z) for p in pts], ya - 1, yo + 1))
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
    y1, y2 = Y_B1 + 2 * BRG["B"], Y_B2
    prof = [(36.0, Y0 + FL_T + 1.0), (39.0, Y0 + FL_T + 1.0), (39.0, y1 + 1.0), (36.7, y1 + 4.0), (36.7, Y_D - 13.0), (R_HUB_END - 1, Y_D - T_HF), (R_FLA, Y_D - T_HF), (R_FLA, Y_D),
            (R_HUB_END, Y_D), (R_HUB_END, Y_D + T_DISC), (40.0, Y_D + T_DISC + 2.0), (36.7, Y_D + T_DISC + 6.0), (36.7, y2 - 4.0), (39.0, y2 - 1.0), (39.0, Y_HUB - 11.0), (R_HUB_END, Y_HUB - 8.0), (R_HUB_END, Y_HUB), (36.0, Y_HUB), (36.0, y2),
            (34.2, y2), (34.2, y1), (36.0, y1)]
    h = rev(prof)
    for d in RS04_FRONT[0::2]:                                     # the hex key to the snout screws passes between five lobes
        h = h.cut(cyl(5.0, P3(53.0, d, Y_D - 14), P3(53.0, d, Y_D + 1)), extrude_xz([(q.x, q.z) for q in (P3(53.0, d - 5.4, 0), P3(62.0, d - 8.0, 0), P3(62.0, d + 8.0, 0), P3(53.0, d + 5.4, 0))], Y_D - 14, Y_D + 1))
    return solid(h)


# ------------------------------------------------------------------------------------------------ hemisphere: 10 segments of 36 deg
SEG, HALF = 10, 18.0
PHASE = 3.0                            # segment 0 at 3 deg + k 36: the snout screws lie midway between two straps
RO = S.R_SPHERE                        # 314.7 tread tops
RS = RO - 4.5                          # 310.2 printed skin under the side pads
T_SH, T_SK, T_LIP = 1.2, 1.25, 2.8     # printed walls: seat of the crown pads, skin of the shoulder (kerb edges), towards the cap
T_S2, T_ROOT, TAPER = 1.2, 6.6, 12.0  # beyond the disc: skin, and how it thickens over 12 deg to its root at the flange
D_SK = 0.6                             # the shoulder's skin grows by this where it runs into the root
R_ROOT, R_BOX, R_FL = 8.0, 5.0, 9.0    # fillets: flange to skin, corners of the main cell, at the disc's flange
E_SH, SY_SH = 1750.0, 54.0             # MPa, printed shell, MJF PA11 (HP 3D HR PA 11 on a Jet Fusion 5200, XY / Z: strength 54 / 54, modulus 1700 / 1800, breaks at 40 / 25 %, Izod notched 7.0 / 4.5 kJ/m2)
E_LOW = 1425.0                         # softest shell: 1500 (lower end of HP's scatter) less 5 % for moisture (Arkema Rilsan BMNO TLD: 1320 dry, 1250 at 50 % humidity)
E_PA12, SY_PA12 = 1440.0, 43.0         # webs and white ring, PA12 filament in the layer (data sheet Gehr FIL-A-GEHR PA12)
POWDER = 1.02                          # what stays in the pockets of the root
T_WALL, T_RIB, A_RIB = 1.6, 2.7, 3.0   # walls round the root's core, and its ribs: one every 3 deg, in planes through the axle
WIN = (256.4, 162.4, 5.0, 6.0)         # window in each rib: r, y, width, height along the skin's normal; where the ribs are stressed least, long in the direction of the load
CORE = 0.150                           # stiffness of the ribbed core against solid material: wheel_fe.core() from one rib with its window
RI = 252.8                             # inner cylinder: 7.8 outside the bowl's equipment, so >= 4 stays when it bends
R_E = 259.0                            # inner radius of the edge ring
Y_E = 69.0                             # inner face of the edge ring
Y_S0 = Y_E + T_AL                      # 72 free edge of the printed shell
SEAT = 275.0                           # crown pad seat
Y_STEP = 107.0                         # crown pads inside, side pads outside
Y_FL = Y_D + T_DISC + T_AL             # 157 flange face: flat disc and star feet are clamped on it
# Half width of the disc's and of the star's straps at r. A drop bends them, second order included, so they are wide where wheel_fe.Pair finds the
# stress: at the hub, half way in and at the rim.
PL_D = ((62.0, 12.0), (78.0, 12.3), (92.0, 9.8), (120.0, 11.3), (138.0, 11.3), (170.0, 9.0), (190.0, 8.2), (208.0, 8.8), (225.0, 11.7), (240.5, 11.7))
PL_S = ((40.0, 10.0), (55.0, 10.0), (73.0, 5.4), (90.0, 5.0), (110.0, 5.4), (125.0, 6.3), (160.0, 6.3), (180.0, 5.8), (200.0, 5.0), (215.0, 5.5), (227.0, 8.0), (236.0, 14.5), (260.0, 14.5))
BEND = 48.0, 237.0                      # the star's bends: as near to the hub's flange and to the rim's clamped ring as their radius of 30 allows (r 43.6 ... 52.4, 232.6 ... 241.4)
W_WEB, WEB, A_WEB = 10.0, (66.0, 226.0), 70.0      # lattice between them: width, from r to r, angle of the struts
R_IN, R_DISC = 240.5, RI - 0.2         # rim ring of the flat disc; its edge centres the shell
R_RIM = 246.0                          # 20 x M4 through both
B_CAP, B_RING, B_LIP = 31.2, 32.45, 32.6     # deg from the axle at R 314.7: cap edge, white ring's edge, first tread block
CAP_TORQUE = .18                       # N m, M4 into the shell insert, see calc_wheel.cap_joint
T_CAP, B_SCR = 1.0, 29.9              # polycarbonate; its screws, deg from the axle
T_IN, T_WEB, T_FLOOR, T_SIDE = 1.0, 1.2, 2.4, 1.4      # inner wall and webs of the box, floor of the main cell at the step, walls behind the lips of the crown pads
WEBS = (88.0, 109.0)                   # circular webs of the box: under the middle of the crown, at the step


def sph(R_, y):
    return math.sqrt(R_ * R_ - y * y)


def arc(R_, a0, a1, n=12):
    """(r, y) points on the sphere R_ between the angles a0, a1 from the axle."""
    return [(R_ * math.sin(math.radians(a0 + (a1 - a0) * k / n)), R_ * math.cos(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def beta(R_, y):
    return math.degrees(math.acos(y / R_))


def poly(*pts):
    return shapely.Polygon([q for p in pts for q in (p if isinstance(p, list) else [p])])


def wire(c, deg):
    """Closed wire of (r, y) points in the half plane at angle deg; neighbours on one sphere are joined by a true arc."""
    c = [p for i, p in enumerate(c) if math.dist(p, c[i - 1]) > 1e-6]
    E = []
    for a, b in zip(c, c[1:] + c[:1]):
        R0, R1 = math.hypot(*a), math.hypot(*b)
        if abs(R0 - R1) < 1e-6 and R0 > 300.0:
            m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            q = R0 / math.hypot(*m)
            E.append(cq.Edge.makeThreePointArc(P3(a[0], deg, a[1]), P3(m[0] * q, deg, m[1] * q), P3(b[0], deg, b[1])))
        else:
            E.append(cq.Edge.makeLine(P3(a[0], deg, a[1]), P3(b[0], deg, b[1])))
    return cq.Wire.assembleEdges(E)


def sec(pg, a0, a1):
    """Revolve a shapely polygon (r, y) about the axle from a0 to a1 deg."""
    pg = pg if isinstance(pg, shapely.Polygon) else max(pg.geoms, key=lambda g: g.area)
    return cq.Solid.revolve(wire(list(pg.exterior.coords)[:-1], a0), [wire(list(i.coords)[:-1], a0) for i in pg.interiors], a1 - a0, Vector(0, 0, 0), Vector(0, 1, 0))


def under(b, d=0.0):
    """(r, y) on the inner face of the skin beyond the disc, or d deeper; towards the lip the skin grows to T_LIP, it carries the cap's edge."""
    top, foot = B_RING + 0.6, beta(RS, Y_FL + 2)
    q = RS - d - np.interp(b, (top, top + 9.0, foot - TAPER, foot - 4.0), (T_LIP, T_S2, T_S2, T_ROOT))
    return q * math.sin(math.radians(b)), q * math.cos(math.radians(b))


@functools.lru_cache
def profile():
    """Printed cross-section (r, y): the closed box, the flange, the skin and its lip; the root is solid here, see infill()."""
    b0 = beta(RS, Y_STEP)
    out = [(RI, Y_S0), (SEAT - 3, Y_S0), (SEAT - 3, 78.0), (SEAT, 75.5), (SEAT, 101.0), (SEAT - 3, 101.0), (SEAT - 3, 109.0), (SEAT, Y_STEP)]
    box_ = poly(out, arc(RS, b0, beta(RS, Y_FL + 3.2)), (RI, Y_FL + 3.2))
    cav = box_.buffer(-T_SH, quad_segs=3).intersection(shapely.Polygon([(0, 0)] + [((RS - t) * math.sin(b), (RS - t) * math.cos(b)) for b in np.radians(np.linspace(40, 90, 101)) for t in [T_SK + D_SK * np.clip((RS * math.cos(b) - 128.0) / 20.0, 0, 1) ** 1.5]])).difference(shapely.box(0, Y_FL, 400, 400)).difference(shapely.unary_union([shapely.box(0, WEBS[0], 400, WEBS[0] + T_WEB), shapely.box(0, WEBS[1], SEAT - 1, WEBS[1] + T_WEB + .2), shapely.box(SEAT - 3, WEBS[1] - 6, 400, Y_STEP + T_FLOOR), *[shapely.box(SEAT - 3 - T_SIDE, y, SEAT - 3, y + 8.0) for y in (Y_S0, 101.0)]]))
    cav = cav.union(shapely.box(RI + T_IN, Y_S0 + T_SH, RI + 4, Y_FL).difference(shapely.unary_union([shapely.box(0, y, 400, y + T_WEB) for y in WEBS])))      # inner wall: 3 lines
    rnd = lambda g, q: g.buffer(-q, join_style="mitre").buffer(q, quad_segs=16 if q > 5 else 5)
    big = [g for g in cav.geoms if g.area > 600]                    # round corners: the skin bends over them, most over the one beside the disc's flange
    cav = shapely.unary_union([rnd(g, R_BOX if g in big else 2.0) for g in cav.geoms])
    for g in big:
        more = rnd(g, R_BOX).difference(rnd(g, R_FL))
        cav = cav.difference(shapely.unary_union([q for q in getattr(more, "geoms", [more]) if q.distance(shapely.Point(RI + 10.0, Y_FL)) < 20.0]).buffer(.01))
    top, foot = B_RING + 0.6, beta(RS, Y_FL + 2)
    skin = poly(arc(RS, foot, B_RING - 0.95, 14), arc(RS, B_RING - 0.95, 28.6, 2)[1:], arc(RS, 28.5, 28.5, 1)[:1], [under(b) for b in (28.5, 30.0, 31.5, *np_lin(top, top + 9.0, 7), *np_lin(top + 11.0, foot - 1.0, 12), foot)])
    out = shapely.unary_union([box_.difference(cav), shapely.box(240.0, Y_FL, RI + 1, Y_FL + 3.2), skin.difference(shapely.box(0, 0, 400, Y_FL + 1.0))])
    out = out.union(out.buffer(R_ROOT, quad_segs=12).buffer(-R_ROOT, quad_segs=12).intersection(shapely.box(240.0, Y_FL + 3.0, 262.0, Y_FL + 40.0)).simplify(0.05))
    out = shapely.remove_repeated_points(out.simplify(0.01), 0.1)          # no splinters for the mesher
    assert out.geom_type == "Polygon" and out.is_valid
    return out


@functools.lru_cache
def infill():
    """The root's core: thin ribs between skin, flange and main cell."""
    q = profile().buffer(-T_WALL, join_style="mitre").buffer(-1.2, quad_segs=6).buffer(1.2, quad_segs=6).simplify(.01)
    return max(getattr(q, "geoms", [q]), key=lambda g: g.area)


def window():
    """Hole in each rib: blast nozzle and brush pass from seam to seam."""
    q = shapely.affinity.scale(shapely.Point(*WIN[:2]).buffer(.5, quad_segs=8), WIN[3], WIN[2])
    return shapely.affinity.rotate(q, 90 - beta(RS, WIN[1]))


T_PAD = 0.7                            # base of the side pads
Y_RIB = 119.0                          # the side pads' closed rib runs from the crown to here; printed solid
STUDS = [(90 - 25.9, (-13.5, -4.5, 4.5, 13.5)), (90 - 38.85, (-9.0, 0.0, 9.0)), (90 - 51.55, (-13.5, -4.5, 4.5, 13.5))]      # row (deg from the axle), angles: symmetric, so mirrored pads fit
TONGUE, T_LAP, PLAY = 2.4, 1.0, 0.3    # deg: 10 ... 13 mm of bonded overlap; thickness of the tongues; mm of glue: the printer is good for 0.2 mm + 0.2 %


def dirv(b, deg):
    """Unit vector b deg from the axle at angle deg."""
    return P3(math.sin(math.radians(b)), deg, math.cos(math.radians(b)))


def turned(prof, b, deg):
    """Small solid of revolution (radius, distance from the robot's centre) about the ray (b, deg)."""
    return revolve_axis(prof, (0, 0, 0), dirv(b, deg) * -1, kernel._perp(dirv(b, deg)))         # the kernel's axis runs backwards


def shell(solid_root=False):
    """One segment. solid_root: for a filament printer, whose slicer fills it with gyroid (PRINTING.md)."""
    s = sec(profile(), -HALF, HALF)
    add, cells = [], shapely.unary_union([shapely.Polygon(i) for i in profile().interiors]).buffer(-0.13)         # the tongues clear the round corners of the next segment
    for y0, y1, r0, r1 in ((79.5, 87.0, SEAT - T_SH - T_LAP - PLAY, SEAT - T_SH), (90.5, 99.5, SEAT - T_SH - T_LAP - PLAY, SEAT - T_SH), (76.0, 87.0, RI + T_IN, RI + T_IN + T_LAP), (90.5, 107.0, RI + T_IN, RI + T_IN + T_LAP), (113.0, 151.0, RI + T_IN, RI + T_IN + T_LAP)):
        inner = r1 < 260
        g = PLAY
        tn = shapely.box(r0 + (g if inner else 0), y0, r1 - (0 if inner else g), y1)
        rt = shapely.box(r0 - (0.3 if inner else 0), y0, r1 + (0 if inner else 0.3), y1)
        add += [sec(tn.intersection(cells), HALF - 0.02, HALF + TONGUE), sec(rt, HALF - 1.0, HALF)]
    box_in = lambda b, d: arc(RS - T_SK - d, b, b, 1)[0]
    for face, b in ((box_in, np_lin(beta(RS, 115.0), beta(RS, 152.0), 9)), (under, np_lin(52.5, 40.5, 9))):
        lap = poly([face(q, PLAY) for q in b], [face(q, T_LAP + PLAY) for q in b[::-1]])
        add += [sec(lap.intersection(cells) if face is box_in else lap, HALF - 0.02, HALF + TONGUE), sec(poly([face(q, -0.3) for q in b], [face(q, T_LAP + PLAY) for q in b[::-1]]), HALF - 1.0, HALF)]
    add += [cyl(5.0, P3(264.0, d, Y_S0 + 1), P3(264.0, d, Y_S0 + 10.5)) for d in (-9.0, 9.0)]                      # inserts of the edge ring
    add += [cyl(5.0, P3(R_RIM, d, Y_FL + 2), P3(R_RIM, d, Y_FL + 10.0)) for d in (-4.0, 4.0)]                     # of the disc pair
    add += [cyl(5.0, dirv(B_SCR, 0) * (RS - 8.0), dirv(B_SCR, 0) * (RS - 1.0))]                                     # of the cap
    add += [sec(shapely.box(SEAT - 4, Y_S0, SEAT, 77.0), d - 0.65, d + 0.65) for d in (-4.5, 4.5)]                # teeth: drive torque into the crown pad
    for b, A in STUDS:
        add += [turned([(0, RS - 1), (2.6, RS - 1), (2.6, RS + 1.1), (3.5, RS + 1.8), (2.6, RS + 2.7), (0, RS + 2.7)], b, a) for a in A]
    s = solid(s.fuse(*add))
    if solid_root:
        return s
    t = math.degrees(T_RIB / 256.0) / 2                             # pockets between the ribs, all joined by the windows and open at the seams: the powder runs out
    pocket, boss = sec(infill(), t, A_RIB - t), fuse(*[cyl(4.3, P3(R_RIM, d, Y_FL), P3(R_RIM, d, Y_FL + 12.0)) for d in (-4.0, 4.0)])
    n = round(HALF / A_RIB)
    return solid(s.cut(*[pocket.rotate(Vector(0, 0, 0), Vector(0, 1, 0), k * A_RIB).cut(boss) for k in range(-n, n)], sec(window(), -HALF - 1, HALF + 1)))


def saddle(half=12.0):
    """Rigid stand for the test of one crown pad and one side pad: the shell's own outside from the crown's seat to |y| 150, solid down to a flat foot."""
    q = shapely.unary_union([profile(), infill()])
    fill = poly((230.0, Y_S0), (262.0, Y_S0), (262.0, 110.5), arc(RS - 0.5, beta(RS - 0.5, 110.5), beta(RS - 0.5, 150.0)), (230.0, 150.0))
    q = shapely.unary_union([q, fill]).intersection(shapely.box(230.0, 0, 400, 150.0))
    foot = cq.Solid.makeBox(200, 200, 200, Vector(245.0, 0, -100))
    return solid(sec(q, -half, half).intersect(foot).cut(*[cyl(3.3, dirv(b, a) * (RS - 12), dirv(b, a) * (RS + 5)) for b, A in STUDS[:1] for a in A if abs(a) < half]))        # room for the pad's mouths: it only lies here


def coupon():
    """Test strip for the bond between the layers (PRINTING.md): stands beside the first shell segment on the printer, as thin as its walls; waist 5 x 1.2 mm."""
    half = [(10.0, 0.0), (10.0, 18.0), (2.5, 25.5), (2.5, 34.5), (10.0, 42.0), (10.0, 60.0)]
    o = shapely.Polygon(half + [(-x, z) for x, z in half[::-1]])
    o = o.buffer(-2.4).buffer(2.4, quad_segs=8).buffer(8.0, quad_segs=16).buffer(-8.0, quad_segs=16)                                 # round: the notch must not decide
    s = cq.Workplane("XZ").polyline(list(o.exterior.coords)[:-1]).close().extrude(T_SH).val()
    return solid(s.cut(*[cyl(4.0, (0, -5, z), (0, 5, z)) for z in (10.0, 50.0)]))


STUD_E = (-16.0, 0.0, 16.0)           # snap studs of a strip on the edge ring, deg from its middle; the ring's screws are at -9 and 9


def edge_ring():
    """Its inner side is countersunk for the heads of the strips' studs."""
    s = tube(R_E, SEAT - 0.2, (0, Y_E, 0), (0, Y_E + T_AL, 0))
    return solid(s.cut(*[turned_at(264.0, PHASE + 36.0 * k + d, [(0, -1), (2.5, -1), (2.5, 1.1), (3.7, 2.3), (3.7, 4), (0, 4)]) for k in range(SEG) for d in STUD_E]))


def turned_at(r, deg, prof):
    """Body of revolution about the line parallel to the axle through (r, deg); profile (radius, height above the ring's outer face)."""
    q = P3(r, deg, 0)
    return revolve_y([(a, Y_E + h) for a, h in prof]).translate(Vector(q.x, 0, q.z))


def stop_strip():
    """Rubber on the edge ring, its face in the plane of the tread's edge: what lands on the side plate when a drop bends the wheel inward. Holes for the heads of the ring's screws."""
    s = sec(shapely.box(R_E + .5, S.WHEEL_IN, SEAT - .5, Y_E - .13), -HALF + .06, HALF - .06)
    s = s.fuse(*[turned_at(264.0, d, [(0, -.5), (2.4, -.5), (2.4, 1.45), (3.5, 2.25), (3.5, 2.5), (2.9, 2.85), (0, 2.85)]) for d in STUD_E])
    return solid(s.cut(*[cyl(4.6, P3(264.0, d, S.WHEEL_IN - 1), P3(264.0, d, Y_E + 1)) for d in (-9.0, 9.0)]).clean())


def disc():
    """Flat disc cut out of one round blank: ten windows with R 6 corners at the hub, R 10 at the rim; between two straps the rim is 16 mm deep, at the straps 12."""
    n, e = len(PL_D), [HALF - math.degrees(math.asin(w / r)) for r, w in PL_D]
    q = [P3(r, sg * a, Y_D - 1) for sg in (1, -1) for (r, _), a in list(zip(PL_D, e))[::sg]]                              # hub to rim on one side, back on the other
    w = cq.Wire.assembleEdges([cq.Edge.makeLine(a, b) for a, b in list(zip(q, q[1:]))[:n - 1]] + [cq.Edge.makeThreePointArc(q[n - 1], P3(R_IN - 4.0, 0, Y_D - 1), q[n])]
                              + [cq.Edge.makeLine(a, b) for a, b in list(zip(q, q[1:]))[n:]] + [cq.Edge.makeThreePointArc(q[-1], P3(PL_D[0][0], 0, Y_D - 1), q[0])])
    w = cq.Solid.extrudeLinear(w, [], Vector(0, T_DISC + 2, 0))
    for rad, r in ((6.0, PL_D[0][0]), (10.0, R_IN)):
        w = w.fillet(rad, [x for x in w.Edges() if abs(x.startPoint().y - x.endPoint().y) > 1 and abs(math.hypot(x.startPoint().x, x.startPoint().z) - r) < .5])
    s = tube(R_HUB_END + 0.1, R_DISC, (0, Y_D, 0), (0, Y_D + T_DISC, 0))
    return solid(s.cut(*[w.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 36.0 * k + HALF) for k in range(SEG)],
                       *[cyl(4.5, P3(53.0, 72.0 * k + 3 * HALF, Y_D - 1), P3(53.0, 72.0 * k + 3 * HALF, Y_D + 5)) for k in range(5)]))


def strap(line, deg):
    c = list(shapely.LineString(line).buffer(T_AL / 2, cap_style="flat", join_style="mitre").exterior.coords)[:-1]
    s = cq.Workplane("XY").polyline(c).close().extrude(30.0).val().translate(Vector(0, 0, -15.0))
    return s.intersect(extrude_xz(list(PL_S) + [(x, -z) for x, z in PL_S[::-1]], 100.0, 250.0)).rotate(Vector(0, 0, 0), Vector(0, 1, 0), deg)


def star():
    """Ten straps in one piece, dished 57 mm: two 17 deg bends each. Its centre lets the heads of the disc screws pass (r 47.2)."""
    y0, y1 = Y_STAR + T_AL / 2, Y_FL - T_AL / 2
    foot = box(239.5, 260.0, Y_FL - T_AL, Y_FL, -23.0, 23.0).intersect(cyl(R_DISC, (0, Y_FL - 9, 0), (0, Y_FL + 1, 0)))
    s = [tube(36.05, 46.8, (0, Y_STAR, 0), (0, Y_STAR + T_AL, 0))]
    for k in range(SEG):
        s += [strap([(44.0, y0), (BEND[0], y0), (BEND[1], y1), (245.0, y1)], 36.0 * k), foot.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 36.0 * k)]
    return solid(fuse(*s))


def star_top(r, side=1):
    return Y_STAR + T_AL / 2 - (r - BEND[0]) * (Y_STAR + T_AL - Y_FL) / (BEND[1] - BEND[0]) + side * 1.53


def web_nodes():
    """[(r, True on the star or False on the disc)] of the struts, which stand at A_WEB, so the cells shrink towards the rim."""
    z = [(WEB[0] + 0.8, True)]
    while z[-1][0] < WEB[1] - 4:
        z.append((z[-1][0] + (star_top(z[-1][0], -1) - Y_D - T_DISC - 0.2) / math.tan(math.radians(A_WEB)), not z[-1][1]))
    return z


def web():
    """Lattice between a strap of the disc and the strap of the star above it, bonded to both."""
    y0, r0, r1, top = Y_D + T_DISC + 0.1, *WEB, lambda r: star_top(r, -1) - 0.1
    o = shapely.Polygon([(r0, y0), (r1, y0), (r1, top(r1)), (r0, top(r0))])
    z = [(r, top(r) if up else y0) for r, up in web_nodes()]
    c = o.buffer(-1.2, join_style="mitre").difference(shapely.LineString(z).buffer(0.8, cap_style="flat"))
    w = cq.Workplane("XY").polyline(list(o.exterior.coords)[:-1]).close().extrude(W_WEB).val()
    for g in getattr(c, "geoms", [c]):
        g = g.buffer(-0.6, join_style="mitre").buffer(0.6, quad_segs=2)
        if g.area > 6:
            w = w.cut(cq.Workplane("XY").workplane(offset=-1).polyline(list(g.exterior.coords)[:-1]).close().extrude(W_WEB + 2).val())
    return solid(w.translate(Vector(0, 0, -W_WEB / 2)))


def plug():
    """EPP from the shaft flange and the star to the cap, in one piece."""
    y0, r1 = Y_STAR + T_AL, 130.0
    return rev_arc([(0, y0 + 0.3), (35.0, y0 + 0.3), (35.0, y0 + 5.4), (46.5, y0 + 5.4), (46.5, star_top(46.5) + 0.4), (r1, star_top(r1) + 0.4)] + arc(RO - T_CAP - 0.05, math.degrees(math.asin(r1 / (RO - T_CAP - 0.05))), 0.0, 3))


def rev_arc(pts):
    return cq.Solid.revolve(wire(pts, 0.0), [], 360.0, Vector(0, 0, 0), Vector(0, 1, 0))


def cap_section():
    return arc(RO, 0, B_CAP, 6) + arc(RO - T_CAP, B_CAP, 28.6, 2) + arc(RO - T_CAP, 28.6, 0, 5)[1:]           # same corners as the ring, for wheel_fe.py


def cap():
    return rev_arc(cap_section()).cut(*[cyl(4.3, dirv(B_SCR, 72.0 * k) * (RO - 0.05), dirv(B_SCR, 72.0 * k) * (RO + 5.0)) for k in range(5)])           # so that no film of sheet lies over the heads


def ring_section(g=0.05):
    return poly(arc(RS + g, 28.6, B_RING - 0.95, 2), arc(RS + 0.85, B_RING - 0.95, B_RING, 1), arc(RO, B_RING, B_CAP + 0.1, 1), arc(RO - T_CAP - g, B_CAP + 0.1, B_CAP, 1), arc(RO - T_CAP - g, B_CAP, 28.6, 2)[1:])


def white_ring():
    """A fifth of the ring; its inner flange lies under the cap, its toe holds down the side pads; a cap screw in its middle."""
    r = sec(ring_section(), -2 * HALF + 0.05, 2 * HALF - 0.05)
    # The ISO 10642 head extends below the PC skin. Match the cap's 90°
    # countersink through the first portion of the white supporting land.
    n = dirv(B_SCR, 0)
    seat = n * (RO - .05)
    dk, clearance = kernel.FHCS[4][0], kernel.CLEAR[4]
    sink = cone(dk / 2 + .2, clearance / 2, seat + .01 * n,
                seat - ((dk - clearance) / 2 + .2) * n)
    return solid(r.cut(cyl(3.1, n * 300., n * 320.), sink).clean())


# ---- tread: half spaces are big boxes; a block is a layer cut by planes through the robot's centre, with 45 deg chamfers
def half_space(o, n, big=130.0):
    n = unit(n)
    x = kernel._perp(n)
    return cq.Workplane(cq.Plane(origin=tuple(o.toTuple()), xDir=tuple(x.toTuple()), normal=tuple(n.toTuple()))).rect(2 * big, 2 * big).extrude(big).val()


def block(layer, R_, ba, bb_, arc_deg, skew, deg, draft=6.0, ch=1.0):
    """Tread block between the latitudes ba, bb_ (deg from the axle), its flanks turning by skew deg from ba to bb_."""
    A, B, C, D = (dirv(b, deg + a) * R_ for b, a in ((ba, -arc_deg / 2 - skew / 2), (bb_, -arc_deg / 2 + skew / 2), (bb_, arc_deg / 2 + skew / 2), (ba, arc_deg / 2 - skew / 2)))
    m = (A + B + C + D) * 0.25
    out = layer
    for p, q in ((A, B), (B, C), (C, D), (D, A)):
        n = (q - p).cross(p)
        n = unit(n if n.dot(m - p) > 0 else n * -1)
        e = unit((p + q) * 0.5)
        for tilt, up in ((draft, 0.0), (45.0, ch)):
            t = math.radians(tilt)
            k = n * math.cos(t) - e * math.sin(t)                       # leans inward towards the top
            o = p - e * (up if up else 0.0)
            out = out.intersect(half_space(o, k))
    return out


def side_pad():
    R0, R1, R2 = RS + 0.05, RS + 0.05 + T_PAD, RO
    b0 = beta(RS, Y_STEP + 0.15)
    base = sec(poly(arc(R0, b0, B_RING - 0.85, 4), arc(R1, B_RING - 0.85, b0, 4)), -HALF + 0.03, HALF - 0.03)
    layer = sec(poly(arc(R1 - 0.3, 75, 27, 4), arc(R2, 27, 75, 4)), -30, 30)
    wedge = sec(poly((60.0, Y_STEP + 0.15), (330.0, Y_STEP + 0.15), (330.0, 330.0), (60.0, 330.0)), -HALF + 0.03, HALF - 0.03)
    out = []
    for i, (ba, bb_) in enumerate(((beta(RO, Y_STEP + 0.25), 58.2), (56.7, 45.5), (44.0, B_LIP))):
        proto = block(layer, RO, ba, bb_, 5.7, 6.5, 0.0)
        for a in ((-22.5, -13.5, -4.5, 4.5, 13.5, 22.5) if i % 2 == 0 else (-18.0, -9.0, 0.0, 9.0, 18.0)):
            q = proto.rotate(Vector(0, 0, 0), Vector(0, 1, 0), a)
            if abs(a) > 10 or i == 0:
                q = q.intersect(wedge)
            if q.Volume() > 1:
                out.append(q)
    b1, b2, c = beta(RO, Y_STEP + 0.25), beta(RO, Y_RIB), math.degrees(1 / RO)                                  # closed rib: an edge parallel to the axle would drop into the grooves
    rib = sec(poly(arc(R1 - 0.3, b2, b1, 2), arc(RO - 1, b1, b1, 1)[:1], arc(RO, b1 - c, b2 + c, 3), arc(RO - 1, b2, b2, 1)[:1]), -HALF + 0.03, HALF - 0.03).intersect(wedge)
    p = base.fuse(rib, *out).clean()
    return solid(p.cut(*[turned([(0, RS - 1), (2.8, RS - 1), (2.8, RS + 1.0), (3.7, RS + 1.7), (2.8, RS + 2.9), (0, RS + 2.9)], b, a) for b, A in STUDS for a in A]))


CELL = dict(N=180, w=1.8, k=4.3, r0=276.4, r1=290.0, band=1.4)    # struts per turn, thickness, kink, core radii, band under the blocks
E_TPU = 20.0                           # MPa at small strain (BASF Ultrafuse TPU 85A, printed flat; 27 upright)
CROWN_F = ((0, 0), (.6, 18), (1.05, 33), (1.72, 58), (2.47, 87), (3.22, 118), (3.97, 150), (4.72, 186), (5.47, 229), (6.0, 272))        # mm, N from wheel_crown.py


def crown_pad():
    c, e = CELL, 0.03
    y1 = Y_STEP - 0.15
    gap = profile().buffer(0.08, join_style="mitre")
    foot = shapely.box(270.0, Y_S0 + 0.2, c["r0"], 109.0).difference(gap).difference(shapely.box(SEAT + 0.1, y1, 300, 120)).difference(shapely.box(0, 0, SEAT - 0.2, 70))
    foot = foot.difference(shapely.box(0, 95.0, SEAT + 0.08, 103.9))                                             # room to hook in: the pad goes on 2.6 mm nearer to the edge, then slides under both lips
    foot = shapely.unary_union([g for g in (foot.geoms if hasattr(foot, "geoms") else [foot]) if g.area > 5])
    core = sec(shapely.unary_union([foot, shapely.box(c["r0"] - 0.05, Y_S0 + 0.2, c["r1"] + 0.05, y1)]), -HALF + e, HALF - e)
    rm, dth = (c["r0"] + c["r1"]) / 2, 360.0 / c["N"]
    voids = []
    for i in range(-10, 10):
        off = lambda r: c["k"] * (1 - abs(r - rm) / ((c["r1"] - c["r0"]) / 2))
        rs = [c["r0"], rm, c["r1"]]
        a0, a1 = (i + 0.5) * dth, (i + 1.5) * dth
        pts = [(r, a0 + math.degrees((off(r) + c["w"] / 2) / r)) for r in rs] + [(r, a1 + math.degrees((off(r) - c["w"] / 2) / r)) for r in rs[::-1]]
        v = shapely.Polygon([(P3(r, a, 0).x, P3(r, a, 0).z) for r, a in pts]).buffer(-0.8, join_style="mitre").buffer(0.8, quad_segs=2)
        voids.append(extrude_xz(list(v.exterior.coords)[:-1], 60.0, 120.0))
    core = core.cut(*voids).cut(*[sec(shapely.box(268, 70, SEAT + 0.02, 78.5), d - 0.75, d + 0.75) for d in (-4.5, 4.5)])
    top = [(r, y) for r, y in S.wheel_profile() if S.WHEEL_IN <= y < Y_STEP - 0.3 and r > 292.5] + [(sph(RO, y1), y1)]
    band = shapely.box(c["r1"], S.WHEEL_IN, c["r1"] + c["band"], y1)
    layer = sec(poly((c["r1"] + 1.0, S.WHEEL_IN), top, (c["r1"] + 1.0, y1)), -HALF - 4, HALF + 4)
    wedge = sec(shapely.box(200, 50, 330, 150), -HALF + e, HALF - e)
    proto = crown_block(layer)
    blocks = []
    for i in range(-5, 5):
        q = proto.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 4.5 * (i + 0.5))
        q = q.intersect(wedge) if i in (-5, -4, 3, 4) else q
        if q.Volume() > 1:
            blocks.append(q)
    return max(core.fuse(sec(band, -HALF + e, HALF - e), *blocks).clean().Solids(), key=lambda q: q.Volume())        # without the crumb of a strut at the seam


def crown_block(layer, arc_deg=3.06, skew=4.5, draft=6.0, ch=1.0):
    """Skewed by one pitch over the crown's width (|y| 68 ... 104), so the tread always carries on the same length of rubber."""
    y0, y1, rt = S.WHEEL_IN, S.CROWN_Y, 297.0
    out = layer
    for sg in (-1, 1):
        p, q = (P3(rt, sg * arc_deg / 2 + s_ * skew / 2, y) for s_, y in ((-1, y0), (1, y1)))
        e = unit(P3(1.0, sg * arc_deg / 2, 0))
        n = unit((q - p).cross(e))
        n = n if n.dot(P3(rt, 0, (y0 + y1) / 2) - (p + q) * 0.5) > 0 else n * -1
        for tilt, up in ((draft, 0.0), (45.0, ch)):
            t = math.radians(tilt)
            out = out.intersect(half_space(p - e * up, n * math.cos(t) - e * math.sin(t)))
    return out


TPU = 1.18e-6                          # kg/mm3 (Bambu, Recreus data sheets)


@functools.lru_cache
def shapes():
    """One of each outer part (left side); mirrored pads for the right wheel."""
    G = {f.__name__: f() for f in (shell, disc, star, web, edge_ring, cap, plug, white_ring, side_pad, crown_pad)}
    for n in ("side_pad", "crown_pad"):
        G[n + "_m"] = G[n].mirror("XY")
    assert all(len(q.Solids()) == 1 for q in G.values()), [n for n, q in G.items() if len(q.Solids()) != 1]
    G["m_shell"] = RHO["pa11"] * G["shell"].Volume() * POWDER
    base = math.radians(36) * T_PAD * RO * (RO * math.cos(math.radians(B_RING)) - Y_STEP) * 0.98
    rib = math.radians(36) * (RO + RS + T_PAD) / 2 * (Y_RIB - Y_STEP - 0.25) * (RO - RS - T_PAD - 0.05)
    G["m_side"] = TPU * (base + rib + (G["side_pad"].Volume() - base - rib) * (0.26 + 0.74 * 0.10))          # rib solid; blocks: 0.9 mm walls, 1 mm top, 10 % inside
    tops = 8 * 36.0 * math.radians(3.06) * 294.5 * 5.6
    G["m_crown"] = TPU * (G["crown_pad"].Volume() - tops * 0.56 * (1 - 0.25))                                 # blocks: 1.8 mm walls, 25 % inside
    return G


# ------------------------------------------------------------------------------------------------ assembly
def snout_screw(side, index, seat, inward):
    return Joint(f"snout_{side}{index}", SNOUT.diameter, seat, inward,
                 [f"snout_{side}", f"plate_{side}", f"drive_{side}"],
                 grade=SNOUT.grade, max_engage=SNOUT.max_engage, L=SNOUT.length, tool_len=130,
                 T=SNOUT.torque, step="W5 snout (last, after the shaft): soft thread in the actuator")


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
        L.append((f"drive_{s}", f"snout_{s}", "5 of the screws clamp both on the plate"))
        add("snout", snout(), "snout", bd="base", rho="al7075")
        add("shaft", shaft(), "shaft", rho="al7075")
        add("hub", hub(), "hub", rho="al7075")
        for k, y in ((0, Y_B1), (1, Y_B1 + BRG["B"]), (2, Y_B2)):
            add(f"bearing{k}", bearing(y), "bearing", render="steel", mass=0.132, kind="cots")
            L += [(f"bearing{k}_{s}", f"hub_{s}", "press fit 72 P7 (outer ring turns: heat the hub to 100 C)"), (f"bearing{k}_{s}", f"snout_{s}", "slip fit 50 g6")]
        for k, y, m in ((0, Y_SH, 0), (1, Y_CIR - SHIM, 2)):
            add(f"shim{k}", tube(25.05, 31.0, (0, y, 0), (0, y + SHIM, 0)), "shim", bd="base", render="steel", mass=0.0044, kind="cots")
            L += [(f"shim{k}_{s}", f"snout_{s}", "on the snout"), (f"shim{k}_{s}", f"bearing{m}_{s}", "against the inner ring")]
        L.append((f"bearing0_{s}", f"bearing1_{s}", "side by side"))
        add("circlip", circlip(), "circlip", bd="base", render="steel", mass=0.0102, kind="cots")
        L += [(f"circlip_{s}", f"snout_{s}", "in its groove, snaps over 4 mm"), (f"circlip_{s}", f"shim1_{s}", "contact")]
        add("vring", vring(), "vring", render="rubber", mass=0.0125, kind="cots")
        L += [(f"vring_{s}", f"hub_{s}", "stretched on 78 mm"), (f"vring_{s}", f"snout_{s}", "lip on the flange")]

        # hemisphere
        turn = lambda q, k, step=2 * HALF: q.rotate(Vector(0, 0, 0), Vector(0, 1, 0), PHASE + step * k)
        G = shapes()
        add("disc", turn(G["disc"], 0), "disc", rho="al7075")
        add("star", turn(G["star"], 0), "star", rho="al7075")
        add("edge_ring", G["edge_ring"], "edge_ring", render="alu_dark", rho="al")
        add("cap", turn(G["cap"], 0), "cap", render="cap", rho="pc")
        add("plug", G["plug"], "plug", render="foam", rho="epp20")
        L += [(f"plug_{s}", f"{q}_{s}", "foam against it") for q in ("cap", "star", "shaft")] + [(f"star_{s}", f"shaft_{s}", "clamped on its flange"), (f"star_{s}", f"disc_{s}", "feet bonded to the rim (3M DP8910NS)")]
        strip = stop_strip()
        for k in range(SEG):
            add(f"stop_strip{k}", turn(strip, k), "stop_strip", render="rubber", mass=TPU * strip.Volume())
            L.append((f"stop_strip{k}_{s}", f"edge_ring_{s}", "three snap studs, snaps over 3 mm, 3M 300LSE tape under it"))
        side, crown = ("side_pad", "crown_pad") if sg > 0 else ("side_pad_m", "crown_pad_m")
        for k in range(SEG):
            q = (k + 1) % SEG
            add(f"shell{k}", turn(G["shell"], k), "shell", render="nylon", mass=G["m_shell"])
            add(f"web{k}", turn(G["web"], k), "web", render="nylon", rho="pa12")
            L += [(f"web{k}_{s}", f"{o_}_{s}", "bonded (3M DP8910NS)") for o_ in ("disc", "star")]
            add(f"side_pad{k}", turn(G[side], k), "side_pad", render="rubber", mass=G["m_side"], hand=s, way=t(dirv(STUDS[1][0], PHASE + 36.0 * k)))
            add(f"crown_pad{k}", turn(G[crown], k), "crown_pad", render="rubber", mass=G["m_crown"], hand=s)
            L += [(f"shell{k}_{s}", f"shell{q}_{s}", "bonded lap (3M DP8910NS)"), (f"side_pad{k}_{s}", f"shell{k}_{s}", "11 snap studs, snaps over 4 mm"), (f"crown_pad{k}_{s}", f"shell{k}_{s}", "two dovetail ribs: slides 2.6 mm to the edge, then off"),
                  (f"crown_pad{k}_{s}", f"edge_ring_{s}", "rib held by the ring"), (f"side_pad{k}_{s}", f"shell{q}_{s}", "over the seam")]
        for k in range(SEG // 2):
            add(f"white_ring{k}", turn(G["white_ring"], k, 4 * HALF), "white_ring", render="white", rho="pa12")
        for k in range(SEG):
            a, m = PHASE + 36.0 * k, f"shell{k}_{s}"
            for i, d in enumerate((-9.0, 9.0)):
                J.append(Joint(f"edge_{s}{k}{i}", 4, t(P3(264.0, a + d, Y_E)), (0, sg, 0), [f"edge_ring_{s}", m], end="insert", head="FHCS", grade="8.8", L=10, tool_len=60, step="W0 edge ring"))
            for i, d in enumerate((-4.0, 4.0)):
                J.append(Joint(f"rim_{s}{k}{i}", 4, t(P3(R_RIM, a + d, Y_D)), (0, sg, 0), [f"disc_{s}", f"star_{s}", m], end="insert", grade="8.8", L=14, tool_len=120, step="W0 disc and star to the shell"))
        for k in range(SEG // 2):
            n = dirv(B_SCR, PHASE + 72.0 * k)
            J.append(Joint(f"cap_{s}{k}", 4, t(n * (RO - 0.05)), t(n * -1), [f"cap_{s}", f"white_ring{k}_{s}", f"shell{2 * k}_{s}"], end="insert", head="FHCS", grade="8.8", L=12, T=CAP_TORQUE, precut=(f"white_ring{k}_{s}",), tool_len=120, step="W6 cap"))
        for k in range(5):
            J.append(Joint(f"disc_{s}{k}", 5, t(P3(51.5, PHASE + HALF + 72.0 * k, Y_D + T_DISC)), n_in, [f"disc_{s}", f"hub_{s}"], grade="10.9", L=12, tool_len=120, step="W2 disc to hub"))

        for k, d in enumerate(RS04_FRONT):
            if k % 2:
                J.append(Joint(f"act_{s}{k}", 4, t(P3(53.0, d, Y0)), n_in, [f"plate_{s}", f"drive_{s}"], head="FHCS", grade="8.8", max_engage=6.0, tool_len=60, step="W1 actuator to plate"))
            else:
                J.append(snout_screw(s, k, t(P3(53.0, d, Y0 + FL_T)), n_in))
        for k, d in enumerate(RS04_OUT):
            J.append(Joint(f"shaft_{s}{k}", 5, t(P3(18.0, d, Y_OUT + SH_FL)), n_in, [f"shaft_{s}", f"drive_{s}"], grade="10.9", max_engage=6.5, L=12, tool_len=140, step="W3 shaft to actuator"))
        for k in range(6):
            J.append(Joint(f"hub_{s}{k}", 5, t(P3(R_PCD_HUB, SCREW_A + 60.0 * k, Y_STAR + T_AL)), n_in, [f"star_{s}", f"shaft_{s}", f"hub_{s}"], grade="10.9", L=14, step="W4 shaft to hub"))
    cut = {f"plate_{s}": [cyl(25.5, (0, sg * (I.PL_IN - 1), 0), (0, sg * (I.PL_OUT + 1), 0))] for sg, s in ((1, "L"), (-1, "R"))}
    import body                                                     # the ring between the two drives: designed with the frame, but it stands in the drives' space and is bolted to nothing else
    k = body.Kit()
    body.drive_axle(k)
    return dict(parts=P + k.P, joints=J + k.J, links=L, cutouts=cut)



def _wheel(s):
    own = ("disc", "star", "web", "edge_ring", "stop_strip", "shell", "side_pad", "crown_pad")
    return lambda n: n.endswith(f"_{s}") and n[: -2].rstrip("0123456789") in own or n.startswith((f"edge_{s}", f"rim_{s}"))


def _half(s, a):
    return lambda n: n.startswith("shell") and n.endswith(f"_{s}") and int(n[5:-2]) // 5 == a


# bonded and screwed together on the bench. The segments lock into each other along the seams, so the ring is made of two halves: five segments one after
# the other, then half to half along the normal of the plane between them, where both seams open in the same direction
UNITS = [("hemisphere L", _wheel("L")), ("hemisphere R", _wheel("R"))]
UNITS += [(f"shell ring {s}", lambda n, s=s: n.startswith("shell") and n.endswith(f"_{s}")) for s in "LR"] + [(f"half shell {'ab'[a]} {s}", _half(s, a)) for s in "LR" for a in (0, 1)]


if __name__ == "__main__":
    # files for the print service, and for the filament version (root solid: the slicer fills it); tri() because OCC's own mesh of the shell is 0.3 % too small
    from tri import tri
    for n, q, t in (("wheel_shell_mjf", shell(), "PA11 without powder"), ("wheel_shell_filament", shell(True), "PA11 if the root were solid: the slicer fills it, PRINTING.md")):
        cq.exporters.export(cq.Workplane(obj=q), os.path.join(OUT, n + ".step"))
        v, f = tri(q, .03)
        X, bb = np.asarray(v)[f], q.BoundingBox()
        V = np.einsum("ij,ij->i", X[:, 0], np.cross(X[:, 1], X[:, 2])).sum() / 6
        assert abs(V / q.Volume() - 1) < .002 and len(q.Shells()) == 1, "mesh differs from the solid, or a closed cell"
        D = np.zeros(len(X), np.dtype([("n", "<3f4"), ("v", "<3,3f4"), ("a", "<u2")]))
        D["v"] = X
        with open(os.path.join(OUT, n + ".stl"), "wb") as g:
            g.write(bytes(80) + np.uint32(len(D)).tobytes() + D.tobytes())
        print(f"{n}: {q.Volume() * RHO['pa11'] * 1e3:.1f} g (mesh {V * RHO['pa11'] * 1e3:.1f}) of {t}; one closed surface: no cell without a way out; {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm")
    cq.exporters.export(cq.Workplane(obj=coupon()), os.path.join(OUT, "wheel_coupon.stl"), tolerance=0.02)
    cq.exporters.export(cq.Workplane(obj=saddle()), os.path.join(OUT, "wheel_pad_saddle.stl"), tolerance=0.02)
