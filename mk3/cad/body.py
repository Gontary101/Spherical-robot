"""
Body module: two identical 5 mm side plates with a rim, tied by 8 mm cross plates that are screwed through the side plates into their
edges. The module is C2 symmetric about z wherever it can be, so front/rear and left/right parts are the same part.

    belly        8 mm plate, 2 mm above the lower edges of the side plates: those slide on the ground, not the plate
    deck         8 mm plate over the battery bay
    bulkhead_F/R 8 mm plates between the drive and the arm actuators: frame, mounting plate and heat path of the electronics on them
"""
from base import *
import iface as I

ZB = (-179.0, -171.0)                  # belly plate
ZD = (-88.0, -80.0)                    # deck
XB = (64.0, 72.0)                      # bulkheads
X_END = 185.0                          # belly, deck
XT = (-185.0, -177.0)                  # rear tie
YP, YO = I.PL_IN, I.PL_OUT
R_RIM = (266.0, 280.0)                 # rim of the side plates; the light seam sits on it
A_RIM = -36.0                          # it starts 36 deg below the horizontal, front and rear
Y_IN = 31.0                            # centre box between the arms: half width inside its walls

AL = dict(material="6061-T6 plate", finish="black anodise")
SPEC = {
    "plate": dict(AL, process="waterjet or laser 5 mm, countersink M4, spot-face none", price=68.0, qty_note="one part, two pieces (180 deg about z)"),
    "belly": dict(AL, process="waterjet 8 mm, tap M4 in the edges", price=38.0),
    "deck": dict(AL, process="waterjet 8 mm, tap M4 in the edges", price=34.0),
    "bulkhead": dict(AL, process="waterjet 8 mm, tap M3 and M4", price=42.0),
    "rear_tie": dict(AL, process="waterjet 8 mm, tap M4 in the edges", price=16.0),
}


def c2(s):
    """Half a turn about the vertical axis: front part -> rear part, left -> right."""
    return s.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180)


def rp(p, side):
    return tuple(p) if side > 0 else (-p[0], -p[1], p[2])


def arc(r, a0, a1, n=24, c=(0.0, 0.0)):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def sector(r0, r1, a0, a1, y0, y1, n=36):
    return extrude_xz(arc(r1, a0, a1, n) + arc(r0, a1, a0, n), y0, y1)


def bar(p, q, w, y0, y1):
    """Flat bar from p to q (x, z), w wide."""
    d = unit((q[0] - p[0], 0, q[1] - p[1]))
    n = Vector(-d.z, 0, d.x) * (w / 2)
    return extrude_xz([(p[0] + n.x, p[1] + n.z), (p[0] - n.x, p[1] - n.z), (q[0] - n.x, q[1] - n.z), (q[0] + n.x, q[1] + n.z)], y0, y1)


def window(cx, cz, w, h, r, y0, y1):
    """Rounded rectangle through y."""
    p = []
    for sx, sz, a in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        p += arc(r, a, a + 90, 6, (cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)))
    return extrude_xz(p, y0, y1)


# ------------------------------------------------------------------------------------------------ frame
def side_plate(y0=YP, y1=YO):
    piv = arc(66.0, -60, 60, 20, (S.PIVOT_X, 0))
    core = hull2d(piv + [(-x, z) for x, z in piv] + [(sx * 192, S.BELLY_Z) for sx in (1, -1)] + [(sx * 92, 82) for sx in (1, -1)])
    s = extrude_xz(core, y0, y1)
    for m in (1, -1):
        end = [(150.0, S.BELLY_Z), (192.0, S.BELLY_Z)] + arc(R_RIM[1], A_RIM, 16, 20) + [(200, 60), (150, 40)]
        s = s.fuse(extrude_xz([(m * x, z) for x, z in end], y0, y1))
        s = s.fuse(bar((m * 80, 70), (m * 172, 212), 16, y0, y1))
    s = s.fuse(sector(*R_RIM, 10, 170, y0, y1, 72), bar((0, 70), (0, 272), 16, y0, y1))
    s = s.cut(*[window(x, -129.0, 66, 58, 9, y0 - 1, y1 + 1) for x in (-138, -52, 52, 138)])
    return solid(s.clean())


FRAME_X = (-168.0, -100.0, -34.0, 34.0, 100.0, 168.0)          # M4 along belly and deck
BH_Z = {1: (-66.0, -40.0, -14.0, 14.0), -1: (-66.0, -40.0, -14.0, 14.0, 40.0)}     # front bulkhead, by side of y


def belly():
    return box(-X_END, X_END, -YP, YP, *ZB)


def deck():
    s = box(-X_END, X_END, -YP, YP, *ZD)
    w = [box(-52, -6, -44, 44, -99, -70), box(6, 52, -44, 44, -99, -70), box(84, 158, -36, 36, -99, -70), box(-158, -84, -36, 36, -99, -70)]
    w += [box(156, 200, 44, 61, -99, -70), box(-200, -156, -61, -44, -99, -70)]          # the arms' lower stops hang here
    return solid(s.cut(*w))


def bulkhead():
    x0, x1 = XB
    s = box(x0, x1, -YP, YP, ZD[1], 24).fuse(box(x0, x1, -YP, 31, 20, 50), box(x0, x1, -Y_IN, Y_IN, 40, 195))
    return solid(s.clean())


def rear_tie():
    s = box(*XT, -YP, YP, ZB[1], ZD[0])
    return solid(s.cut(box(XT[0] - 1, XT[1] + 1, -42, 42, -156, -103)))


# ------------------------------------------------------------------------------------------------ assembly
class Kit:
    """Collects parts, joints and links of the module."""
    def __init__(self):
        self.P, self.J, self.L, self.cut = [], [], [], {}

    def add(self, name, shape, body="base", key=None, render="alu_dark", rho=None, mass=None, kind="custom", **kw):
        self.P.append(Part(name, shape, body, render, rho=rho, mass=mass, kind=kind, spec={**SPEC.get(key or name, {}), **kw}))
        return name

    def screw(self, name, d, seat, n, members, **kw):
        self.J.append(Joint(name, d, tuple(seat), tuple(n), members, **kw))

    def link(self, a, b, how):
        self.L.append((a, b, how))


def frame(k):
    for s, sg in (("L", 1), ("R", -1)):
        k.add(f"plate_{s}", side_plate() if sg > 0 else c2(side_plate()), key="plate", rho="al")
    k.add("belly", belly(), rho="al")
    k.add("deck", deck(), rho="al")
    k.add("bulkhead_F", bulkhead(), key="bulkhead", rho="al")
    k.add("bulkhead_R", c2(bulkhead()), key="bulkhead", rho="al")
    k.add("rear_tie", rear_tie(), rho="al")
    for s, sg in (("L", 1), ("R", -1)):
        n = (0, -sg, 0)
        f = lambda nm, x, z, m: k.screw(nm, 4, (x, sg * YO, z), n, [f"plate_{s}", m], head="FHCS", grade="8.8", L=12, step="B1 frame")
        for i, x in enumerate(FRAME_X):
            f(f"belly_screw_{s}{i}", x, sum(ZB) / 2, "belly")
            f(f"deck_screw_{s}{i}", {168.0: 148.0, -168.0: -148.0}.get(x, x) if sg * x > 0 else x, sum(ZD) / 2, "deck")
        for m, t in ((1, "F"), (-1, "R")):
            for i, z in enumerate(BH_Z[sg * m]):
                f(f"bulkhead_screw_{t}{s}{i}", m * sum(XB) / 2, z, f"bulkhead_{t}")
        for i, z in enumerate((-152.0, -107.0)):
            f(f"tie_screw_{s}{i}", sum(XT) / 2, z, "rear_tie")


def build():
    k = Kit()
    frame(k)
    return dict(parts=k.P, joints=k.J, links=k.L, cutouts=k.cut)


UNITS = []
