"""
Body module. Two identical 5 mm side plates are the frame; bent 2.5 mm sheets tie them (belly pan, deck, two bulkheads, mast box).
Whatever can be is C2 symmetric about z, so the front part is also the rear one and the left one also the right one.

    bowls       on the outer face of each plate: a crescent battery pack 13S3P around the axle, above it a ring of power electronics around the
                hub (cover = printed ring, floor = the plate, which is the heat sink). Take the wheel off (5 screws) and both are open
    belly       two equal drawers on one pan: front the computer, rear for the user; one quarter turn of a knob, no tool
    centre      mast box: LiDAR on two rods with a rack, E-stop in front of it, a payload bay before and behind it
    belt        printed panels front and rear with camera, lights and a socket; rim of the plates with a light line

Coordinates: everything is written for the front / the left side; c2() gives the other one.
"""
from base import *
import iface as I

YP, YO = I.PL_IN, I.PL_OUT
T = 2.5                                # bent cross members
ZB = (-179.0, -176.5)                  # belly pan, 2 mm above the lower edges of the plates: those slide on the ground, the pan does not
ZD = (-88.0, -85.5)                    # deck
XB = (64.0, 66.5)                      # bulkheads
X_END = 184.0                          # pan and deck
R_RIM = (266.0, 280.0)                 # rim of the side plates; the light line sits on it
A_RIM = -36.0                          # it starts 36 deg below the horizontal, front and rear
Y_BOX = 33.0                           # centre box between the arms, outside of its 2 mm walls

SHEET = dict(material="5052-H32 sheet", process="laser cut, bend, press PEM nuts", finish="black anodise")
PRINT = dict(material="PA12", process="MJF print", finish="dyed black")
SPEC = {
    "plate": dict(material="6061-T6 plate 5 mm", process="waterjet, countersink M4, tap M3, press PEM nuts", finish="black anodise", price=72.0, qty_note="one part, two pieces"),
    "belly_pan": dict(SHEET, price=34.0), "deck": dict(SHEET, price=26.0),
    "bulkhead": dict(SHEET, price=18.0, qty_note="front and rear from one flat pattern, the front one has two more tabs"),
}


def c2(s):
    """Half a turn about the vertical axis: front -> rear, left -> right."""
    return s.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180)


def arc(r, a0, a1, n=24, c=(0.0, 0.0)):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def sector(r0, r1, a0, a1, y0, y1, n=36):
    return extrude_xz(arc(r1, a0, a1, n) + arc(r0, a1, a0, n), y0, y1)


def bar(p, q, w, y0, y1):
    """Flat bar from p to q (x, z), w wide."""
    d = unit((q[0] - p[0], 0, q[1] - p[1]))
    n = Vector(-d.z, 0, d.x) * (w / 2)
    return extrude_xz([(p[0] + n.x, p[1] + n.z), (p[0] - n.x, p[1] - n.z), (q[0] - n.x, q[1] - n.z), (q[0] + n.x, q[1] + n.z)], y0, y1)


def rrect(cx, cz, w, h, r):
    p = []
    for sx, sz, a in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        p += arc(r, a, a + 90, 6, (cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)))
    return p


def window(cx, cz, w, h, r, y0=YP - 1, y1=YO + 1):
    return extrude_xz(rrect(cx, cz, w, h, r), y0, y1)


def pxz(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


class Kit:
    """Collects the module. `both` adds a part and its C2 copy, `screw2` a joint and its copy (member names: {s} is F/R or L/R)."""
    def __init__(self):
        self.P, self.J, self.L, self.cut = [], [], [], {}

    def add(self, name, shape, key=None, body="base", render="alu_dark", rho=None, mass=None, kind="custom", **kw):
        self.P.append(Part(name, shape, body, render, rho=rho, mass=mass, kind=kind, spec={**SPEC.get(key or name, {}), **kw}))
        return name

    def both(self, name, shape, tags="FR", **kw):
        for t, s in ((tags[0], shape), (tags[1], c2(shape))):
            self.add(f"{name}_{t}", s, key=kw.get("key", name), **{k: v for k, v in kw.items() if k != "key"})

    def screw(self, name, d, seat, n, members, **kw):
        self.J.append(Joint(name, d, tuple(seat), tuple(n), members, **kw))

    def screw2(self, name, d, seat, n, members, tags="FR", **kw):
        o = {"F": "R", "R": "F", "L": "R"}
        swap = {"F": ("F", "R"), "L": ("L", "R")}[tags[0]]
        for i, t in enumerate(tags):
            q = lambda v: tuple(v) if i == 0 else (-v[0], -v[1], v[2])
            self.screw(name.format(s=t), d, q(seat), q(n), [m.format(s=t, L="LR"[i], R="RL"[i]) for m in members], **kw)

    def link(self, a, b, how):
        self.L.append((a, b, how))

    def link2(self, a, b, how, tags="FR"):
        for i, t in enumerate(tags):
            self.L.append((a.format(s=t, L="LR"[i], R="RL"[i]), b.format(s=t, L="LR"[i], R="RL"[i]), how))


# ------------------------------------------------------------------------------------------------ frame
def side_plate():
    """Left plate."""
    piv = arc(66.0, -60, 60, 20, (S.PIVOT_X, 0))
    core = hull2d(piv + [(-x, z) for x, z in piv] + [(sx * 192, S.BELLY_Z) for sx in (1, -1)] + [(sx * 92, 80) for sx in (1, -1)])
    s = extrude_xz(core, YP, YO)
    for m in (1, -1):
        end = [(150.0, S.BELLY_Z), (192.0, S.BELLY_Z)] + arc(R_RIM[1], A_RIM, 14, 20) + [(200, 60), (150, 40)]
        s = s.fuse(extrude_xz([(m * x, z) for x, z in end], YP, YO))
        s = s.fuse(bar((m * 80, 70), (m * 172, 212), 14, YP, YO))
    s = s.fuse(sector(*R_RIM, 8, 172, YP, YO, 72), bar((0, 70), (0, 272), 16, YP, YO))
    w = [window(x, -128.5, ww, 57, 8) for x, ww in ((-107, 34), (-43, 70), (43, 70), (107, 34))]
    w.append(cyl(42.0, (-S.PIVOT_X, YP - 1, 0), (-S.PIVOT_X, YO + 1, 0)))      # behind the arm actuator: cable, air
    w += [window(m * 222, -82, 36, 40, 8) for m in (1, -1)] + [window(-X_CAM, Z_KNOB, 9.0, 21.0, 2.0)]        # strike of the rear drawer's latch
    w += [foot(a, .12) for a in SEAM_FEET]
    for m in (1, -1):
        w.append(extrude_xz(hull2d([(m * x, z) for x, z in arc(5, 0, 360, 12, (94, 70)) + arc(5, 0, 360, 12, (128, 62)) + arc(5, 0, 360, 12, (122, 53)) + arc(5, 0, 360, 12, (94, 53))]), YP - 1, YO + 1))
        w.append(extrude_xz(hull2d([(m * x, z) for x, z in arc(5, 0, 360, 12, (94, -66)) + arc(5, 0, 360, 12, (135, -66)) + arc(5, 0, 360, 12, (125, -53)) + arc(5, 0, 360, 12, (94, -53))]), YP - 1, YO + 1))
    return solid(s.cut(*w).clean())


PAN_X = (-168.0, -86.0, 0.0, 86.0, 168.0)
DECK_X = (-168.0, -86.0, 0.0, 86.0, 126.0)                       # left side: the lower stop of the front arm hangs beside the deck
BH_Z = {1: (-62.0, -33.0, -8.0), -1: (-62.0, -33.0, -8.0, 18.0, 42.0)}      # front bulkhead, by side of y


def belly_pan():
    y = YP - T
    x = X_END - 1.5
    return fuse(box(-x, x, -YP, YP, *ZB), box(-x, x, y, YP, ZB[0], -161), box(-x, x, -YP, -y, ZB[0], -161))


def deck():
    s = box(-X_END, X_END, -YP, YP, *ZD)
    f = box(-X_END, 156, YP - T, YP, ZD[0], -72)
    s = fuse(s, f, c2(f)).cut(box(156, X_END + 1, 45, YP + 1, ZD[0] - 1, 0), box(-X_END - 1, -156, -YP - 1, -45, ZD[0] - 1, 0))
    n = box(-164.0, -139.0, YP - T - 1, YP + 1, -83.0, -70)                      # screw ends of the battery connector
    return solid(s.cut(n, c2(n), *[box(a, b, -38, 38, -99, -70) for a, b in ((-170, -96), (-78, -8), (8, 78), (96, 170))]).clean())


def bulkhead(front):
    x0, x1 = XB
    s = box(x0, x1, -YP + T + .3, YP - T - .3, ZD[1], -71).fuse(box(x0, x1, -YP, YP, -71.9, -1), box(x0, x1, -YP, 31, -5, 52), box(x0, x1, -31, 31, 50, 96), box(x0, x1 + 15, YP - T, YP, -72, -1), box(x0, x1 + 15, -YP, -YP + T, -72, 52))
    if front:
        s = s.fuse(box(50, x0 + 1, 31 - T, 31, 68, 96), box(50, x0 + 1, -31, -31 + T, 68, 96))
    s = s.cut(box(x0 - 1, x1 + 1, -40, 40, -72, -52), box(x0 - 1, x1 + 1, -22, 22, 62, 84), box(x0 - 1, x1 + 1, -45, 20, -28, -4))
    return solid(s.clean())


def frame(k):
    k.both("plate", side_plate(), "LR", rho="al")
    k.add("belly_pan", belly_pan(), rho="al")
    k.add("deck", deck(), rho="al")
    k.add("bulkhead_F", bulkhead(True), key="bulkhead", rho="al")
    k.add("bulkhead_R", c2(bulkhead(False)), key="bulkhead", rho="al")
    kw = dict(end="pem", head="FHCS", grade="8.8", step="B1 frame", tool_len=60)
    f = lambda n, x, z, m, y=1: k.screw2(n, 4, (x, y * YO, z), (0, -y, 0), ["plate_{L}" if y > 0 else "plate_{R}", m], tags="LR", **kw)
    for i, x in enumerate(PAN_X):
        f(f"pan_screw_{{s}}{i}", x, -169.0, "belly_pan")
        f(f"deck_screw_{{s}}{i}", DECK_X[i], -79.0, "deck")
    for y in (1, -1):
        for i, z in enumerate(BH_Z[y]):
            k.screw2(f"bulkhead_screw_{{s}}{'ab'[y < 0]}{i}", 4, (74.0, y * YO, z), (0, -y, 0), ["plate_{L}" if y > 0 else "plate_{R}", "bulkhead_{s}"], **kw)


# ------------------------------------------------------------------------------------------------ battery packs (left)
CELL = dict(d=21.25, h=70.6, m=0.070)
RC = (174.3, 196.3, 218.3)             # three concentric rows; a radial triple is one parallel group, the 13 groups follow each other along the arc
PITCH = math.degrees(2 * math.asin(22.4 / 2 / RC[0]))
TH = [-90.0 + (k - 6) * PITCH for k in range(13)]
Y_CELL = 68.0                          # inner end of the cells; stack: G10 floor 65-66.5, nickel-copper strip, holder, cells, holder, strip, cover
LUG = ((172.0, 8.0, 7.5), (196.0, 8.0, 5.5), (220.0, 8.0, 7.5))       # end lugs: radius, distance from the end, corner radius (M5, M3, M5)
Z_BMS = (-150.0, -136.0)

SPEC.update({
    "cells": dict(pn="Samsung SDI INR21700-50S", supplier="nkon.nl / akkuteile.de", price=4.9, qty=39, verified=True, url="https://nkon.nl/en/samsung-inr21700-50s-5000mah-35a-stock.html",
                  source="Samsung data sheet copy + dealers: 21.25 x 70.6 max, 70 g, 5.0 Ah, 25 A continuous (35 A with temperature cut-off)"),
    "bms": dict(pn="Daly smart BMS NMC 13S 60 A (CAN, RS485, UART)", supplier="Daly", price=48.0, verified=True, url="https://manuals.plus/asin/B0CXM5Y78Y",
                source="manual: 123 x 65 x 14 mm, 0.17-0.21 kg, 60 A; charge current 30 or 60 A depending on the listing, 30 assumed"),
    "pack_fuse": dict(pn="Littelfuse 4998060.M-M6 (MIDI 70 V, 60 A)", supplier="Littelfuse / Mouser", price=6.0, verified=False, source="data sheet for the ratings; length and hole distance from the 32 V MIDI family"),
    "pack_floor": dict(material="G10 / FR4 sheet 1.5 mm", process="waterjet", finish="none", price=14.0),
    "pack_frame": dict(material="PA12 FR (PA 2210 FR, UL94 V-0)", process="SLS print, 1.6 mm wall", finish="dyed black", price=66.0),
    "pack_window": dict(material="clear polycarbonate sheet 2 mm, UL94 V-0 (Exolon FR clear, or Tuffak FI)", process="routed", finish="none, bonded into the rebate (clear neutral silicone)", price=14.0, verified=True,
                        url="https://www.arcat.com/product/exolon-fr-223411", source="maker: Exolon FR is V-0 from 2 mm, clear from 2 to 5 mm; Tuffak FI is V-0 at 1.52 mm"),
    "holder": dict(material="PC-ABS FR", process="FDM print, 5 mm", finish="none", price=9.0),
    "strips": dict(material="copper 0.3 mm + nickel 0.2 mm", process="laser cut, spot welded to the cells", finish="none", price=11.0),
    "sbs": dict(pn="Anderson SBS50 (housing with contacts)", supplier="Mouser / TE dealers", price=9.0, verified=True, source="Anderson data sheet: 55.9 x 36.1 x 16.5, 84.8 mated, 50 A, hot plug, touch safe, genderless"),
})


def pack_outline(o, lugs=False):
    """Prism y 0 ... 1 of the pack, o inside its outer surface."""
    a = 48.9 - math.degrees(o / 196.0)
    s = sector(160.3 + o, 231.6 - o, -90 - a, -90 + a, 0, 1, 48)
    zf = -133.6 - o
    x = math.sqrt((160.3 + o) ** 2 - zf ** 2) + 2
    s = s.fuse(extrude_xz([(-x, zf), (x, zf)] + [(x, -160.3 - o - 4), (-x, -160.3 - o - 4)], 0, 1).cut(cyl(0.1, (0, 0, 900), (0, 1, 900))))
    if lugs:
        for sg in (1, -1):
            s = s.fuse(extrude_xz(hull2d([q for r, d, c in LUG for q in arc(c - o, 0, 360, 24, lug(sg, r, d))] + [pxz(166, -90 + sg * 47), pxz(226, -90 + sg * 47)]), 0, 1))
    return solid(s.clean())


def lug(sg, r, d):
    return pxz(r, -90 + sg * (48.9 + math.degrees(d / r)))


def prism(s, y0, y1):
    """Unit prism (y 0 ... 1) stretched to y0 ... y1."""
    w = cq.Workplane(obj=s).faces("<Y").wires().vals()
    f = cq.Face.makeFromWires(w[0], w[1:])
    return cq.Solid.extrudeLinear(f, Vector(0, y1 - y0, 0)).translate(Vector(0, y0, 0))


def cells():
    return [cyl(CELL["d"] / 2, (x, Y_CELL, z), (x, Y_CELL + CELL["h"], z)) for r in RC for x, z in [pxz(r, t) for t in TH]]


def holder(y, lip):
    """5 mm: pockets 4 mm deep around the cell ends, 1 mm lip (lip = -1 toward the plate)."""
    s = sector(162.5, 229.6, -90 - 47.9, -90 + 47.9, y, y + 5, 48)
    a, b = (y + 1, y + 6) if lip < 0 else (y - 1, y + 4)
    s = s.cut(*[cyl(CELL["d"] / 2 + .12, (x, a, z), (x, b, z)) for r in RC for x, z in [pxz(r, t) for t in TH]])
    s = s.cut(*[cyl(7.0, (x, y - 1, z), (x, y + 6, z)) for r in RC for x, z in [pxz(r, t) for t in TH]])
    d = PITCH / 2
    return solid(s.cut(*[cyl(3.6, (x, y - 1, z), (x, y + 6, z)) for r in ((RC[1] + RC[2]) / 2,) for x, z in [pxz(r, t + d) for t in TH[:-1]]]))


def strips(first, y):
    """Series strips on one side: single at one end, then pairs of columns."""
    g = ([(0, 0)] if first else []) + [(k, k + 1) for k in range(1 if first else 0, 12, 2)] + ([] if first else [(12, 12)])
    return compound([sector(RC[0] - 7, RC[2] + 7, TH[a] - 2.3, TH[b] + 2.3, y, y + .5, 4) for a, b in g])


def packs(k):
    y0, yt = YO, 143.3
    ol = lambda o, l=False: pack_outline(o, l)
    k.both("pack_floor", prism(ol(0, True), y0, y0 + 1.5), "LR", render="nylon_light", rho="gfrp")
    c = prism(ol(0), y0 + 1.5, yt).fuse(prism(ol(0, True), y0 + 1.5, y0 + 10)).cut(prism(ol(1.6), y0 + 1, yt - 3.0), prism(ol(4.0), yt - 4, yt + 1), prism(ol(0.8), yt - 2.0, yt + 1))
    k.both("pack_frame", solid(c.clean()), "LR", render="nylon", rho="pa12")
    k.both("pack_window", prism(ol(1.0), yt - 2.0, yt), "LR", render="polycarb", rho="pc")
    k.link2("pack_window_{s}", "pack_frame_{s}", "bonded", "LR")
    k.both("holder_in", holder(Y_CELL - 1, -1), "LR", key="holder", render="orange", rho="pc")
    k.both("holder_out", holder(Y_CELL + CELL["h"] - 4, 1), "LR", key="holder", render="orange", rho="pc")
    k.both("cells", compound(cells()), "LR", render="battery", mass=39 * CELL["m"], kind="cots")
    k.both("strips_in", strips(True, Y_CELL - 1.5), "LR", key="strips", render="brass", rho="brass")
    k.both("strips_out", strips(False, Y_CELL + CELL["h"] + 1), "LR", key="strips", render="brass", rho="brass")
    k.both("bms", box(-61.5, 61.5, 70, 135, *Z_BMS), "LR", render="alu", mass=0.19, kind="cots")
    k.both("pack_fuse", box(62.6, 74.4, 75, 116, -144, -136.2), "LR", render="polycarb", mass=0.012, kind="cots")
    for a, b, how in (("holder_in", "cells", "press fit pockets"), ("holder_out", "cells", "press fit pockets"), ("strips_in", "cells", "spot welded"), ("strips_out", "cells", "spot welded"),
                      ("bms", "pack_frame", "bonded with thermal silicone"), ("pack_fuse", "pack_frame", "bolted to the leads, held in a clip"), ("strips_in", "holder_in", "on it"), ("strips_out", "holder_out", "on it"),
                      ("cells", "pack_floor", "gap filled with neutral silicone"), ("strips_in", "pack_floor", "gap filled with neutral silicone")):
        k.link2(a + "_{s}", b + "_{s}", how, "LR")
    for i, (sg, j) in enumerate([(sg, j) for sg in (1, -1) for j in (0, 1, 2)]):
        x, z = lug(sg, *LUG[j][:2])
        if j == 1:
            k.screw2(f"pack_m3_{{s}}{i}", 3, (x, y0, z), (0, 1, 0), ["pack_floor_{s}", "pack_frame_{s}"], tags="LR", end="insert", head="FHCS", step="P pack on the bench")
        else:
            k.screw2(f"pack_m5_{{s}}{i}", 5, (x, y0 + 10, z), (0, -1, 0), ["pack_frame_{s}", "pack_floor_{s}", "plate_{s}"], tags="LR", end="pem", grade="8.8", tool_len=130, step="B6 packs")
    # ---- connector pair behind the pack (left; in front on the right side): the pack's half pulls off
    z0, y1 = -82.0, YO + 16.5
    k.both("sbs_body", box(-191.9, -136.0, YO, y1, z0 - 18.05, z0 + 18.05).cut(box(-192, -164.7, YO + 4, y1 - 4, z0 - 14, z0 + 14)), "LR", key="sbs", render="red", mass=0.055, kind="cots")
    k.both("sbs_pack", box(-220.8, -192.0, YO, y1, z0 - 18.05, z0 + 18.05).fuse(box(-192.0, -165.0, YO + 4.2, y1 - 4.2, z0 - 13.8, z0 + 13.8)), "LR", key="sbs", render="red", mass=0.055, kind="cots")
    k.link2("sbs_pack_{s}", "sbs_body_{s}", "plugged", "LR")
    k.link2("sbs_pack_{s}", "pack_frame_{s}", "10 AWG leads through a grommet", "LR")
    for i, d in enumerate((6.4, 25.5)):
        k.screw2(f"sbs_screw_{{s}}{i}", 3, (-136.0 - d, y1, z0), (0, -1, 0), ["sbs_body_{s}", "plate_{s}"], tags="LR", L=22, tool_len=120, step="B5 connectors")


# ------------------------------------------------------------------------------------------------ power rings (left coordinates)
RING = (66.0, 127.6)                   # inner and outer radius of the cover
YT = (YO, YO + 2.0)                    # printed tray: floor and pockets for the boards
Y_RING = 102.0
POSTS = (90.0, -90.0, 20.0, -20.0, 160.0, -160.0)
STOP_HEAD = (86.8, 14.9)               # M8 head of the front arm's upper stop on the plate: the tray has a hole, the box above it stands on feet

SPEC.update({
    "contactor": dict(pn="Albright SW60B-?? 12 V continuous coil, 96 V blowouts", supplier="Albright dealers", price=58.0, verified=True, source="Albright SW60 data sheet: 81 x 37 x 33, 0.198 kg, 80 A thermal, M6 studs, M4 side holes 17 and 29.7 from the base, 5.75 deep"),
    "wago": dict(pn="WAGO 221-615", supplier="Farnell / RS 1750358", price=1.6, qty=2, verified=True, url="https://www.farnell.com/datasheets/2617045.pdf", source="WAGO data sheet: 36.7 x 10.1 x 21.1, 7.1 g, 0.5-6 mm2, 41 A"),
    "relay": dict(pn="Pololu 2482 relay carrier 12 V SPDT", supplier="Pololu", price=7.95, verified=True, url="https://www.pololu.com/product/2482", source="vendor page: 25.4 x 30.5 x 22.9, 16 g"),
    "rc_relay": dict(pn="Pololu 2804 RC switch with relay", supplier="Pololu", price=19.95, verified=True, url="https://www.pololu.com/product/2804", source="vendor page: 25.4 x 34.3 x 22.9, 17 g"),
    "rc_rx": dict(pn="RadioMaster ER4 ELRS PWM receiver", supplier="RadioMaster", price=14.99, verified=True, source="vendor page: 30 x 15 x 5, 3 g; fail-safe 'no pulses' to be set and tested"),
    "bus_cap": dict(pn="Nichicon LGW 2200 uF 80 V snap-in 22 x 40", supplier="Mouser", price=4.5, verified=False, source="usual size of the class"),
    "precharge": dict(pn="Arcol HS50 47R J", supplier="RS 1623499", price=5.5, verified=True, source="RS: 49.1 long, 14.8 high, 28 over the flange; hole pattern 39.7 x 21.4 from memory, to be measured"),
    "brake_res": dict(pn="Arcol HS50 2R2 J", supplier="RS", price=5.5, verified=True, source="as HS50 47R"),
    "clamp": dict(pn="ODrive Regen Clamp (without terminals)", supplier="ODrive Robotics PWR-CLMP1", price=89.0, verified=True, url="https://docs.odriverobotics.com/v/latest/hardware/regen-clamp-datasheet.html", source="data sheet: 66 x 50 x 15.3, 28 g, 10-58 V, 80 A peak brake current"),
    "dcdc12": dict(pn="Pololu 5677 D42V110F12 (12 V 9 A, input to 60 V)", supplier="Pololu", price=69.95, verified=True, url="https://www.pololu.com/product/5677", source="vendor page: 31.8 x 43.2 x 11.4, 15 g"),
    "dcdc24": dict(pn="Pololu 5579 D42V55F24 (24 V 4 A, input to 60 V)", supplier="Pololu", price=47.95, verified=True, url="https://www.pololu.com/product/5579", source="vendor page; 25.4 x 25.4 x 9 as its 12 V sister"),
    "reg5": dict(pn="Pololu 2850 D24V25F5 (5 V 2.5 A)", supplier="Pololu", price=25.95, verified=True, url="https://www.pololu.com/product/2850", source="vendor page: 17.8 x 17.8 x 8.8, 2.6 g"),
    "servo_if": dict(pn="Waveshare Bus Servo Adapter (A)", supplier="Waveshare", price=5.0, verified=False, source="size 42 x 33 assumed"),
    "amp": dict(pn="Adafruit 3006 MAX98357A I2S amplifier 3 W", supplier="Adafruit", price=5.95, verified=False, source="19.4 x 17.8 x 3 from memory of the product page"),
    "led_drv": dict(pn="Adafruit 5648 MOSFET driver", supplier="Adafruit", price=3.95, verified=False, source="25.4 x 17.8 from memory of the product page", qty=2),
    "dc_fuse": dict(pn="Littelfuse FHAC0002 inline ATO holder with 15 A 58 V fuse", supplier="Mouser", price=5.0, verified=False, source="size assumed"),
    "ring_cover": dict(PRINT, price=32.0, qty_note="one part, two pieces; 1 mm EPDM tape on the rim"),
    "ring_tray_L": dict(PRINT, price=16.0), "ring_tray_R": dict(PRINT, price=16.0),
})
# name: angle, inner radius, tangential width, radial height, y0, y1, look, mass; y0 = YO: stands on the plate through a window of the tray (heat)
RING_L = {
    "contactor": (180, 70, 81, 37, YO, 98, "motor_black", 0.198),
    "wago_plus": (0, 79, 36.7, 21.1, 71, 91.2, "orange", 0.0143), "wago_minus": (0, 101.2, 36.7, 21.1, 71, 91.2, "nylon_light", 0.0143),
    "rc_relay": (65, 70, 25.4, 34.3, 67, 90, "pcb", 0.017), "relay_pre": (90, 70, 25.4, 30.5, 67, 90, "pcb", 0.016), "relay_coil": (115, 70, 25.4, 30.5, 67, 90, "pcb", 0.016),
    "dc_fuse": (42, 82, 9, 36, 67, 88, "polycarb", 0.015), "bus_cap": (-68, 73, 41, 22, 67, 89, "nylon", 0.022), "precharge": (-113, 71, 49.1, 28, YO, 79.8, "alu", 0.045),
}
RING_R = {
    "clamp": (180, 71, 66, 50, YO + 1, 81.3, "pcb", 0.028),
    "wago_mplus": (0, 79, 36.7, 21.1, 71, 91.2, "orange", 0.0143), "wago_mminus": (0, 101.2, 36.7, 21.1, 71, 91.2, "nylon_light", 0.0143),
    "servo_if": (96, 71, 42, 33, 67, 79, "pcb", 0.012), "dcdc24": (62, 71, 25.4, 25.4, YO + 1, 75, "pcb", 0.009), "amp": (126, 71, 17.8, 19.4, 67, 70, "pcb", 0.003),
    "reg5": (41, 84, 17.8, 17.8, 67, 75.8, "pcb", 0.003), "dcdc12": (-68, 71, 43.2, 31.8, YO + 1, 76.4, "pcb", 0.015), "brake_res": (-113, 71, 49.1, 28, YO, 79.8, "alu", 0.045),
    "led_drv": (-32, 88, 17.8, 25.4, 67, 75, "pcb", 0.006),
}


def blk(a, ri, w, h, y0, y1, g=0.0):
    """Box standing at angle a (deg, x -> z) around the axle, grown by g in the plane."""
    return rot_y(box(ri - g, ri + h + g, y0, y1, -w / 2 - g, w / 2 + g), -a)


def ring_tray(items):
    r0, r1 = RING
    s = tube(r0 + 1.0, r1, (0, YT[0], 0), (0, YT[1], 0))
    walls, holes = [], [cyl(8.6, (STOP_HEAD[0], YO - 1, STOP_HEAD[1]), (STOP_HEAD[0], YO + 9, STOP_HEAD[1]))]
    for a, ri, w, h, y0, y1, *_ in items.values():
        top = min(y0 + 7.0, y1 - 1)
        walls.append(blk(a, ri, w, h, YT[0], top, 1.7))
        holes.append(blk(a, ri, w, h, y0 if y0 > YO + 2 else YO - 1, 200, 0.25))
        d = 0.5 * min(w, h)                                         # corner pockets only: the middles stay open for wires
        holes.append(blk(a, ri - 5, w - d, h + 10, YT[1], 200))
        holes.append(blk(a, ri + d / 2, w + 10, h - d, YT[1], 200))
    for a, ri, w, h, y0, *_ in items.values():
        if y0 > YT[1] + 1:                                          # on feet
            walls.append(blk(a, ri, w, h, YT[0], y0, 0))
    s = s.fuse(*walls).intersect(tube(r0 + 2.8, r1 - 1.9, (0, YO, 0), (0, 200, 0)).fuse(tube(r0 + 1.0, r1, (0, YO, 0), (0, YT[1], 0))))
    s = s.cut(*holes)
    for a, ri, w, h, y0, *_ in items.values():
        if y0 > YT[1] + 1:
            s = s.fuse(blk(a, ri, w, h, YT[0], y0).cut(blk(a, ri + 2, w - 4, h - 4, YT[1], y0 + 1), holes[0]))
    for a in (33.0, -147.0):                                        # cable grommets over the windows of the plate
        x, z = pxz(113.0, a)
        s = s.cut(cyl(8.0, (x, YO - 1, z), (x, YO + 9, z)))
    return solid(s.cut(*[cyl(4.7, (*pxz(119.0, a)[:1], YT[1], pxz(119.0, a)[1]), (pxz(119.0, a)[0], 200, pxz(119.0, a)[1])) for a in POSTS]).clean())


def ring_cover():
    r0, r1 = RING
    y0 = YT[1]
    s = tube(r0, r1, (0, y0, 0), (0, Y_RING, 0)).cut(tube(r0 + 1.6, r1 - 1.6, (0, y0 - 1, 0), (0, Y_RING - 1.6, 0)))
    for a in POSTS:
        x, z = pxz(119.0, a)
        s = s.fuse(cyl(4.4, (x, y0, z), (x, Y_RING, z)))
    return solid(s.clean())


def resistor(it):
    a, ri, w, h, y0, y1 = it[:6]
    return blk(a, ri, w, h, y0, y0 + 2.5).fuse(blk(a, ri + 6.9, w - 8, 14.2, y0, y1))


def rings(k):
    k.both("ring_cover", ring_cover(), "LR", render="nylon", rho="pa12")
    for side, items, f in (("L", RING_L, lambda q: q), ("R", RING_R, c2)):
        k.add(f"ring_tray_{side}", f(ring_tray(items)), render="nylon_light", rho="pa12")
        for n, it in items.items():
            key = {"wago_plus": "wago", "wago_minus": "wago", "wago_mplus": "wago", "wago_mminus": "wago", "relay_pre": "relay", "relay_coil": "relay"}.get(n, n)
            g = blk(*it[:6])
            if n == "contactor":
                a, ri, w, h, y0, y1 = it[:6]                         # body 63 long, two M6 studs at its upper end
                g = box(-ri - h, -ri, y0, y1, -40.5, 22.5).fuse(*[cyl(3.0, (x, (y0 + y1) / 2, 22), (x, (y0 + y1) / 2, 40.5)) for x in (-88.5 - 10.5, -88.5 + 10.5)])
            elif n in ("precharge", "brake_res"):
                g = resistor(it)
            elif n == "bus_cap":
                g = rot_y(cyl(11.0, (73 + 11, 78, -20.5), (73 + 11, 78, 20.5)), -it[0])
            k.add(n, f(g), key=key, render=it[6], mass=it[7], kind="cots")
            k.link(n, f"ring_tray_{side}", "snap pocket")
            if n in ("clamp", "dcdc12", "dcdc24"):
                k.add(f"{n}_pad", f(blk(*it[:4], YO, YO + 1)), key="pad", render="tpu", mass=it[2] * it[3] * 2.5e-6, kind="consumable")
        for i, a in enumerate(POSTS):
            x, z = pxz(119.0, a)
            p, n = (Vector(x, 85.0, z), Vector(0, -1, 0)) if side == "L" else (Vector(-x, -85.0, z), Vector(0, 1, 0))
            k.screw(f"ring_screw_{side}{i}", 3, p.toTuple(), n.toTuple(), [f"ring_cover_{side}", f"ring_tray_{side}", f"plate_{side}"], cbore=True, L=25, tool_len=120, step="B7 power rings")
    for i, d in enumerate((17.0, 29.7)):
        k.screw(f"contactor_screw{i}", 4, (-88.5, YP, -40.5 + d), (0, 1, 0), ["plate_L", "contactor"], head="FHCS", max_engage=5.75, L=10, step="B4 left ring")
    a = RING_L["precharge"][0]
    for n, f, pl in (("precharge", lambda x, z: (x, z), "L"), ("brake_res", lambda x, z: (-x, z), "R")):
        for i, q in enumerate((1, -1)):
            v = Vector(71 + 14 + q * 10.7, 0, q * 19.85)
            x, z = f(*[v.x * math.cos(math.radians(a)) - v.z * math.sin(math.radians(a)), v.x * math.sin(math.radians(a)) + v.z * math.cos(math.radians(a))])
            y = 1 if pl == "L" else -1
            k.screw(f"{n}_screw{i}", 3, (x, y * (YO + 2.5), z), (0, -y, 0), [n, f"plate_{pl}"], L=8, tool_len=60, step="B4 left ring" if y > 0 else "B4 right ring")
    k.link("rc_rx", "rc_relay", "foam tape")
    k.add("rc_rx", rot_y(box(72, 102, 90, 95, -7.5, 7.5), -65), render="pcb", mass=0.003, kind="cots")
    k.link("wago_plus", "wago_minus", "side by side")
    k.link("wago_mplus", "wago_mminus", "side by side")


SPEC["pad"] = dict(pn="gap pad 1 mm, 3 W/mK (sheet)", supplier="Mouser", price=2.0, material="silicone gap pad")


# ------------------------------------------------------------------------------------------------ light seams on the rims
SEAM_N, SEAM_A = 6, 42.0                                             # segments per side, degrees each
SEAM_FEET = [A_RIM + SEAM_A * (k + .5) + d for k in range(SEAM_N) for d in (-13.0, 13.0)]
SPEC.update({
    "seam": dict(PRINT, price=2.2, qty_note="12 equal pieces; the feet slide sideways into the dovetails of the rim, a drop of silicone keeps them there"),
    "led_line": dict(pn="FCOB LED strip 3 mm wide, 12 V, 3000 K, 7-8 W/m (cut to 1.24 m), covered with milky silicone", supplier="superlightingled.com p-4022", price=9.0, verified=True,
                     url="https://www.superlightingled.com/narrowest-3mm-cob-led-white-light-strip-12v-384chipsm-cri90-p-4022.html", source="vendor page: 3 mm wide, 12 V, 8 W/m, cut every 20.83 mm"),
})


def foot(a, g=0.0):
    """Dovetail of the light seam in the rim, 6 deep; g > 0: its slot."""
    r = R_RIM[1]
    p = [(r + (1 if g else .01), -2.6 - g), (r, -2.6 - g), (r - 6 - g, -4.4 - g), (r - 6 - g, 4.4 + g), (r, 2.6 + g), (r + (1 if g else .01), 2.6 + g)]
    return rot_y(extrude_xz(p, YP + .1 - g * 10, YO - .1 + g * 10), -a)


def seams(k):
    y0, y1 = YP + .1, YO - .1
    seg = sector(R_RIM[1], 286.6, A_RIM + .1, A_RIM + SEAM_A - .1, y0, y1, 14).cut(sector(283.4, 290, A_RIM, A_RIM + SEAM_A, 60.9, 64.1, 14))
    seg = solid(seg.fuse(*[foot(a) for a in SEAM_FEET[:2]]).clean())
    for n in range(SEAM_N):
        k.both(f"seam{n}", rot_y(seg, -SEAM_A * n), "LR", key="seam", render="nylon", rho="pa12")
        k.link2(f"seam{n}_{{s}}", "plate_{s}", "dovetail, silicone", "LR")
        k.link2("led_line_{s}", f"seam{n}_{{s}}", "potted in the channel", "LR")
    k.both("led_line", sector(283.4, 286.4, A_RIM + .3, A_RIM + 252 - .3, 60.9, 64.1, 72), "LR", render="led", mass=0.022, kind="cots")


# ------------------------------------------------------------------------------------------------ belly drawers (front coordinates)
DX = (4.0, 183.0)
DY = 56.0
DZ = (-176.0, -91.5)                   # outside: floor, lid
TS = 1.5
Y_FACE = (-59.0, 33.0)                 # the belt panels leave the strip of the arm open
X_CAM, Z_KNOB, Y_KNOB = 197.5, -125.0, -20.0
X_LATCH = 232.0                        # outer face of the wall that carries the latch
Z_PCB = (-156.5, -154.9)
SPEC.update({
    "drawer": dict(SHEET, material="5052-H32 sheet 1.5 mm", price=29.0, qty_note="same flat pattern, the front one with openings for the ports"),
    "drawer_lid": dict(SHEET, material="5052-H32 sheet 1.5 mm", price=12.0),
    "drawer_face": dict(PRINT, price=38.0),
    "latch": dict(pn="Southco E3 VISE ACTION, wing knob, key locking CH751, fixed grip 35 mm (zinc)", supplier="Southco", price=16.0, verified=True,
                  source="Southco handbook E3: hole 22.5 with 19.1 flats, knob 28/56 x 21.5, body 40 deep, cam reach 45, 300 N static"),
    "slide_tape": dict(pn="UHMW-PE film tape 0.5 mm, 100 wide", supplier="McMaster", price=9.0),
    "j401": dict(pn="Seeed 102110769 reComputer J401 carrier with 256 GB NVMe and M.2 WiFi card", supplier="Seeed Studio", price=179.0, verified=True, source="vendor drawing: 100 x 80, ports on one 100 mm edge; hole positions scaled from a photo, measure before pressing the standoffs"),
    "orin_nx": dict(pn="NVIDIA Jetson Orin NX 16 GB (900-13767-0000-000)", supplier="Seeed / Arrow", price=699.0, verified=True, source="NVIDIA: 69.6 x 45 mm SO-DIMM; price of autumn 2025 dealers"),
    "heat_block": dict(material="6061-T6 45 x 40 x 8", process="saw, face", finish="none, thermal epoxy to the drawer floor", price=6.0),
    "imu": dict(pn="DAMIAO DM-IMU-L1 (BMI088, USB / CAN)", supplier="DAMIAO", price=35.0, verified=True, source="vendor drawing: 36 x 26 x 9, 31 x 22 holes, 11.5 g"),
    "can_if": dict(pn="InnoMaker USB2CAN (gs_usb, 1 Mbit/s)", supplier="InnoMaker", price=29.0, verified=True, source="vendor drawing: 50 x 31 board; height 14 from another listing"),
    "can_tray": dict(PRINT, price=6.0),
    "main_plug": dict(pn="Molex Micro-Fit 3.0 panel mount, 12 circuits (43020-1200 + 43025-1200)", supplier="Mouser", price=4.0, verified=False, source="12 V, CAN 2 x 2, E-stop sense, servo bus, speaker; size from memory"),
    "wifi_ant": dict(pn="Molex 146153 flex antenna, U.FL", supplier="Mouser", price=3.5, verified=False, source="usual size"),
    "standoff": dict(pn="PEM SOS-M3-18 self-clinching standoff", supplier="PennEngineering", price=0.6, verified=True, source="PEM catalogue: M3, length 18, hex 4.8 / d 5.4"),
})
FACE_SCREWS = ((-51.0, -98.5), (26.5, -98.5), (-51.0, -148.0), (26.5, -148.0))


def drawer(front):
    x0, x1 = DX
    s = box(x0, x1, -DY, DY, DZ[0], DZ[1] - TS).cut(box(x0 + TS, x1 - TS, -DY + TS, DY - TS, DZ[0] + TS, 0))
    if front:                                                       # tabs for the lid, ports, plug
        for x in (14, 160):
            for y in (1, -1):
                s = s.fuse(box(x, x + 14, min(y * (DY - 11), y * (DY - 1)), max(y * (DY - 11), y * (DY - 1)), DZ[1] - 2 * TS, DZ[1] - TS))
        s = s.cut(box(x1 - 3, x1 + 1, -48.5, 50.5, -173.0, -155.6), box(x1 - 3, x1 + 1, -40, -12, -124, -112))
    else:
        s = s.cut(box(x0 + 30, x1 - 30, -DY - 1, DY + 1, -126, 0))                 # low sides: easy to reach into
    return solid(s)


def drawer_face():
    y0, y1 = Y_FACE
    a0, a1 = -36.6, -18.0
    skin = sector(284.0, S.BELT_R, a0, a1, y0, y1, 12)
    x, z = pxz(286, a0)
    p = [(DX[1], -175.6), (x, z), pxz(286, a1 - 0.6), (DX[1], -91.5)]
    shell = extrude_xz(p, y0, y1).cut(extrude_xz([(DX[1] - 1, -173.6), (x, z + 2.4), (400, z + 2.4), (400, 0), (DX[1] - 1, 0)], y0 + 2, y1 - 2))
    s = shell.fuse(skin)
    s = s.fuse(box(X_LATCH - 3, X_LATCH, y0, y1, -168, -92).intersect(cyl(285, (0, -70, 0), (0, 70, 0))))
    s = s.fuse(cyl(32.0, (X_LATCH - 1, Y_KNOB, Z_KNOB), (300, Y_KNOB, Z_KNOB)).intersect(cyl(285.5, (0, -70, 0), (0, 70, 0))))
    s = s.cut(cyl(30.0, (X_LATCH, Y_KNOB, Z_KNOB), (320, Y_KNOB, Z_KNOB)), cyl(11.3, (X_LATCH - 9, Y_KNOB, Z_KNOB), (320, Y_KNOB, Z_KNOB)))
    room = box(0, 400, y0, y1, -181, 0)
    for y, z in FACE_SCREWS:
        s = s.fuse(cyl(5.0, (DX[1], y, z), (DX[1] + 9.5, y, z)).intersect(room), box(DX[1], DX[1] + 9.5, *((y0, y) if y < 0 else (y, y1)), z - 5, z + 5))
    return solid(s.intersect(room).clean())


def latch():
    y, z, xo = Y_KNOB, Z_KNOB, X_LATCH
    s = cyl(14.0, (xo, y, z), (xo + 21.5, y, z)).fuse(box(xo + 5, xo + 21.5, y - 28, y + 28, z - 7, z + 7))
    s = s.fuse(cyl(11.0, (xo - 33, y, z), (xo + 1, y, z)), tube(11.0, 14.5, (xo - 11, y, z), (xo - 3, y, z)), cyl(5.0, (xo - 40, y, z), (xo - 30, y, z)))
    return s.fuse(box(X_CAM - 2.0, X_CAM + 2.0, y - 45.0, y + 9, z - 9, z + 9))


def j401():
    x1 = DX[1] - TS - 0.5
    zb, zt = Z_PCB
    s = box(x1 - 80, x1, -50, 50, zb, zt)
    for y0, y1, h, d in ((40, 49.5, 11, 14), (19, 34, 6, 12), (-0.3, 14.6, 15.6, 17), (-17.7, -2, 15.6, 17), (-36.4, -20, 13.5, 21), (-47, -39, 4, 8)):       # DC jack, HDMI, USB x 2, RJ45, USB-C
        s = s.fuse(box(x1 - d, x1 + 1.4, y0, y1, zb - h, zb + .1))
    s = s.fuse(box(x1 - 62, x1 - 40, -35, 45, zt - .1, zt + 3.2), box(x1 - 70, x1 - 65, -36, 36, zb - 5, zb + .1))                                          # M.2 cards, module socket
    return solid(s)


def drawers(k):
    x0, x1 = DX
    fl = DZ[0] + TS
    for t, f in (("F", lambda q: q), ("R", c2)):
        k.add(f"drawer_{t}", f(drawer(t == "F")), key="drawer", rho="al")
        k.add(f"drawer_face_{t}", f(drawer_face()), key="drawer_face", render="nylon", rho="pa12")
        k.add(f"latch_{t}", f(latch()), key="latch", render="steel", mass=0.075, kind="cots")
        k.add(f"slide_tape_{t}", f(box(x0 + 1, x1 - 1, -50, 50, ZB[1], DZ[0])), key="slide_tape", render="nylon_light", mass=0.009, kind="consumable")
    k.link2("latch_{s}", "drawer_face_{s}", "nut behind the wall")
    k.link2("latch_{s}", "plate_{R}", "cam in the slot")
    for i, (y, z) in enumerate(FACE_SCREWS):
        k.screw2(f"face_screw_{{s}}{i}", 3, (x1 - TS, y, z), (1, 0, 0), ["drawer_{s}", "drawer_face_{s}"], end="insert", L=8, tool_len=80, step="D drawers on the bench")
    # ---- computer drawer
    k.add("drawer_lid", box(x0, x1 - TS - .1, -DY, DY, DZ[1] - TS, DZ[1]).fuse(box(x1 - TS - .2, x1, -DY, DY, DZ[1] - .01, DZ[1])), rho="al")
    for i, (x, y) in enumerate(((21, 50.5), (21, -50.5), (167, 50.5), (167, -50.5))):
        k.screw(f"lid_screw{i}", 3, (x, y, DZ[1]), (0, 0, -1), ["drawer_lid", "drawer_F"], end="pem", head="BHCS", L=5, step="D drawers on the bench")
    k.add("j401", j401(), render="pcb", mass=0.115, kind="cots")
    xb = x1 - TS - 0.5 - 80
    k.add("orin_nx", box(xb + 1.5, xb + 46.5, -34.8, 34.8, Z_PCB[0] - 9.0, Z_PCB[0] - 5.2), render="motor_black", mass=0.028, kind="cots")
    k.link("orin_nx", "j401", "SO-DIMM socket, two clips")
    k.add("heat_block", box(xb + 4, xb + 44, -22.5, 22.5, fl, fl + 8), render="alu", rho="al")
    k.add("nx_pad", box(xb + 4, xb + 44, -20, 20, fl + 8, Z_PCB[0] - 9.0), key="pad", render="tpu", mass=0.004, kind="consumable")
    k.link("heat_block", "drawer_F", "thermal epoxy")
    k.link("orin_nx", "heat_block", "gap pad")
    for i, (a, y) in enumerate(((3.8, 46.3), (3.8, -46.3), (62.4, 46.3), (62.4, -46.3))):
        n = f"standoff{i}"
        k.add(n, cyl(2.7, (xb + a, y, fl), (xb + a, y, Z_PCB[0])), key="standoff", render="steel", rho="ss", kind="cots")
        k.link(n, "drawer_F", "self-clinching")
        k.screw(f"j401_screw{i}", 3, (xb + a, y, Z_PCB[1]), (0, 0, -1), ["j401", n], L=6, tool_len=40, step="D drawers on the bench")
    ct = box(10, 68, -52, 52, fl, fl + 2.0)
    for q in ((12, 62.9, 14, 45.9), (12, 62.9, -45.9, -14)):
        g = lambda d, z0, z1, ex=0, ey=0: box(q[0] - d - ex, q[1] + d + ex, q[2] - d - ey, q[3] + d + ey, z0, z1)
        ct = ct.fuse(g(1.8, fl, fl + 9).cut(g(.2, fl + 4, fl + 20), g(-3, fl - 1, fl + 20), g(-10, fl + 2, fl + 20, 0, 15)))
    k.add("can_tray", solid(ct.cut(box(14, 64, -9, 9, -200, 0)).clean()), render="nylon_light", rho="pa12")
    k.link("can_tray", "drawer_F", "foam tape")
    for i, y in enumerate((29.95, -29.95)):
        k.add(f"can_if{i}", box(12.1, 62.8, y - 15.8, y + 15.8, fl + 4, fl + 5.6).fuse(box(14, 30, y - 8, y + 8, fl + 5.5, fl + 16), box(50, 60, y - 8, y + 8, fl + 5.5, fl + 14)), key="can_if", render="pcb", mass=0.014, kind="cots")
        k.link(f"can_if{i}", "can_tray", "snap pocket")
    k.add("imu", box(70, 96, -18, 18, fl, fl + 9), render="motor_black", mass=0.0115, kind="cots")
    k.link("imu", "drawer_F", "bonded with structural acrylic")
    k.add("main_plug", box(x1 - 14, x1 + 9, -39.5, -12.5, -123.5, -112.5).fuse(box(x1, x1 + 1.2, -42, -10, -126, -110)), render="nylon", mass=0.012, kind="cots")
    k.link("main_plug", "drawer_F", "snap-in")
    for i, y in enumerate((-49.5, 12.0)):
        k.add(f"wifi_ant{i}", box(X_LATCH - 3.6, X_LATCH - 3.0, y, y + 12, -166, -131), key="wifi_ant", render="brass", mass=0.001, kind="cots")
        k.link(f"wifi_ant{i}", "drawer_face_F", "self-adhesive")


GROUPS = [frame, packs, rings, seams, drawers]


def build():
    k = Kit()
    for g in GROUPS:
        g(k)
    return dict(parts=k.P, joints=k.J, links=k.L, cutouts=k.cut)


def _pack(s):
    own = [f"{n}_{s}" for n in ("pack_floor", "pack_frame", "pack_window", "holder_in", "holder_out", "cells", "strips_in", "strips_out", "bms", "pack_fuse", "sbs_pack")]
    return lambda n: n in own or n.startswith(f"pack_m3_{s}")


def _drawer(t):
    own = [f"{n}_{t}" for n in ("drawer", "drawer_face", "latch")] + (["drawer_lid", "j401", "orin_nx", "heat_block", "can_tray", "can_if0", "can_if1", "imu", "main_plug", "wifi_ant0", "wifi_ant1"] if t == "F" else [])
    return lambda n: n in own or n.startswith((f"face_screw_{t}",) + (("lid_screw", "j401_screw", "standoff") if t == "F" else ()))


UNITS = [("computer drawer", _drawer("F")), ("user drawer", _drawer("R")), ("battery pack L", _pack("L")), ("battery pack R", _pack("R"))]
