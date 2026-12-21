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
    w = [window(x, -128.5, ww, 57, 8) for x, ww in ((-128, 76), (-43, 70), (43, 70), (128, 76))]
    w += [window(m * 222, -82, 36, 40, 8) for m in (1, -1)]
    for m in (1, -1):
        w.append(extrude_xz(hull2d([(m * x, z) for x, z in arc(5, 0, 360, 12, (92, 70)) + arc(5, 0, 360, 12, (128, 62)) + arc(5, 0, 360, 12, (119, 45)) + arc(5, 0, 360, 12, (94, 45))]), YP - 1, YO + 1))
        w.append(extrude_xz(hull2d([(m * x, z) for x, z in arc(5, 0, 360, 12, (92, -66)) + arc(5, 0, 360, 12, (135, -66)) + arc(5, 0, 360, 12, (119, -43)) + arc(5, 0, 360, 12, (94, -43))]), YP - 1, YO + 1))
    return solid(s.cut(*w).clean())


PAN_X = (-168.0, -86.0, 0.0, 86.0, 168.0)
DECK_X = (-168.0, -86.0, 0.0, 86.0, 140.0)                       # left side: the lower stop of the front arm hangs beside the deck
BH_Z = {1: (-62.0, -33.0, -8.0), -1: (-62.0, -33.0, -8.0, 18.0, 42.0)}      # front bulkhead, by side of y


def belly_pan():
    y = YP - T
    return fuse(box(-X_END, X_END, -YP, YP, *ZB), box(-X_END, X_END, y, YP, ZB[0], -161), box(-X_END, X_END, -YP, -y, ZB[0], -161))


def deck():
    s = box(-X_END, X_END, -YP, YP, *ZD)
    f = box(-X_END, 156, YP - T, YP, ZD[0], -72)
    s = fuse(s, f, c2(f)).cut(box(156, X_END + 1, 45, YP + 1, ZD[0] - 1, 0), box(-X_END - 1, -156, -YP - 1, -45, ZD[0] - 1, 0))
    return solid(s.cut(*[box(a, b, -38, 38, -99, -70) for a, b in ((-170, -96), (-78, -8), (8, 78), (96, 170))]).clean())


def bulkhead(front):
    x0, x1 = XB
    s = box(x0, x1, -YP, YP, ZD[1], -1).fuse(box(x0, x1, -YP, 31, -5, 52), box(x0, x1, -31, 31, 50, 96), box(x0, x1 + 15, YP - T, YP, -72, -1), box(x0, x1 + 15, -YP, -YP + T, -72, 52))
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


GROUPS = [frame]


def build():
    k = Kit()
    for g in GROUPS:
        g(k)
    return dict(parts=k.P, joints=k.J, links=k.L, cutouts=k.cut)


UNITS = []
