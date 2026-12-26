"""
Body module. Two handed plates with integral arches form the sides of the frame; a bent pan and a machined channel tie them; the mast box stands on the ring between the drives and carries the bays.
Whatever can be is C2 symmetric about z, so the front part is also the rear one and the left one also the right one.

    bowls       on the outer face of each plate, one ring of sectors around the hub with equal gaps: a crescent battery pack 13S3P under the axle, contactor (left)
                or regen clamp (right) above it, two trays of terminals, in front of the pack the relays (left) or the 12 V side (right), behind it the battery connector.
                On top the computer in a cross-ventilated housing (left) and the converters (right): the plate takes their heat, and that of the resistors. Wires on arcs
                around the axle. Take the wheel off (5 screws) and all of it is open, one hex key each for M3 and M5
    belly       two equal cargo drawers on one pan, front and rear, 1.8 l each; one quarter turn of a knob, no tool
    centre      mast box: LiDAR on two rods with a rack, E-stop and sockets in front of it, a cargo bay behind it; IMU in the middle of the deck
    belt        printed panels front and rear: camera behind a window, looking 20 deg down, lights, a socket; the rear one carries the antennas. Light line on the rims

Limit of use: 4 kg of cargo in the whole robot, of that 1.5 kg in each drawer and 1 kg in the rear bay (CARGO). A label in each of the three says so.

Coordinates: everything is written for the front / the left side; c2() gives the other one.
"""
import re

from base import *
import iface as I
import shapely
import shapely.affinity

YP, YO = I.PL_IN, I.PL_OUT
T = 2.0                                # bent cross members
TP, TD = 1.5, 4.0                      # pan and deck web
ZB = (-178.0, -176.5)                  # belly pan, 3 mm above the lower edges of the plates: those slide on the ground, the pan does not
ZD = (-85.5 - TD, -85.5)                    # deck
XB = (64.0, 66.0)                      # end walls of the mast box; behind them the bays
X_END = {"pan": 157.5, "deck": 150.0}   # beyond it the arms pass, down to -93 deg when they run into their stops (sweep.py)
R_RIM = (252.0, 279.0, 283.0, 287.0)   # rim of the side plates: inside at front and rear, inside over the top, floor of the light line's groove, top of the 2 mm lip in front of that groove
R_FLANGE, T_WEB = (228.0, 238.0), 1.5     # printed rim: its flange lies under the end of the plate and under the arch; thickness of flange and web
R_PLATE = 244.5                        # metal backing ends here
R_SLOT = 246.0                         # retain access slots of the printed part
A_LINE, A_RAMP, A_WIDE = -26.0, -36.0, 36.0            # polar, front (rear: the mirror image): the light line starts; the face has fallen back, down to the belly; end of the wide part
R_HEAT = 130.0                         # top of the closed middle of the side plates
REST = (-98.1, 103.5)                  # post on which the folded front arm lies (module arm)
Y_BOX = 33.0                           # centre box between the arms, outside of its 2 mm walls

SHEET = dict(material="5052-H32 sheet 2 mm", process="laser cut, bend, press PEM nuts", finish="black anodise")
PRINT = dict(material="PA12", process="MJF print", finish="dyed black")
SPEC = {
    "plate": dict(material="7075-T651 billet, certified yield >=430 MPa and tensile >=490 MPa in service directions, 27 mm finished depth", process="CNC mill both faces, 5 mm web with 20 mm integral ribbed arch, 15 mm at panel seats, 5 mm cutter R0.4, R3 at spoke roots and R1.25 end roots, finish two 1.20 mm insulated feed bores before anodising, drill and tap per side including four M4 through 7 mm integral lands for the battery", finish="black anodise, mask threads and fits", fit="2 x 8 N7 for the arm detent pins", qty_note="one L and one R, different drilling patterns, machining quotation required"),
    "belly_pan": dict(
        material="6061 sheet 1.5 mm, T6 after forming, certified proof >=230 MPa and tensile >=260 MPa",
        process="Form O sheet, bend R1.5 across grain, solution treat, quench in fixture, age to T6, finish holes",
        finish="black anodise, mask nut sites, press M4 PEM nuts after ageing and coating",
        note="Quote needed. Check bend coupons and temper, reject cracks or bow. Verify hardness for inserts.",
        price=120.0),
    "deck": dict(material="7075-T651, require certified yield >=430 MPa and tensile >=490 MPa in service directions", process="mill channel from stress-relieved plate, alternate faces, R4 inside and R7 outside, tap 14 M4 through", finish="black anodise, mask threads", price=180.0, note="Budget estimate only, obtain quote and flatness report"),
    "lug_pad": dict(material="5052-H32 plate 52 x 29 x 2", process="saw, bond, then drill 2 x 4.3 through wall and pad", finish="black anodise", price=2.0),
}


def c2(s):
    """Half a turn about the vertical axis: front -> rear, left -> right."""
    return s.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 180)


def arc(r, a0, a1, n=24, c=(0.0, 0.0)):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def sector(r0, r1, a0, a1, y0, y1, n=36):
    return extrude_xz(arc(r1, a0, a1, n) + arc(r0, a1, a0, n), y0, y1)


def rrect(cx, cz, w, h, r):
    p = []
    for sx, sz, a in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        p += arc(r, a, a + 90, 6, (cx + sx * (w / 2 - r), cz + sz * (h / 2 - r)))
    return p


def window(cx, cz, w, h, r, y0=YP - 1, y1=YO + 1):
    return extrude_xz(rrect(cx, cz, w, h, r), y0, y1)


def pxz(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


RHO["peek"] = 1.32e-6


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
def win(pts, r=5.0, m=1, y=(YP - 1, YO + 1)):
    """Window through the plate: convex polygon with corners rounded to r, one for all or one each (pts: x, z of the sharp corners)."""
    n, q = len(pts), []
    rs = r if isinstance(r, tuple) else (r,) * n
    c = (sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n)
    for k in range(n):
        a, b, d = (Vector(pts[(k + i) % n][0], 0, pts[(k + i) % n][1]) for i in (-1, 0, 1))
        u, v = (a - b).normalized(), (d - b).normalized()
        w = (u + v).normalized()
        o = b + w * (rs[k] / math.sqrt(max(1e-9, (1 - u.dot(v)) / 2)))
        q += arc(rs[k], 0, 345, 23, (o.x, o.z))
    return extrude_xz(hull2d([(m * x, z) for x, z in q]), *y)


def kidney(cx, r0, r1, a, da, m=1):
    """Curved window about (cx, 0), a the middle, da the half angle."""
    s = sector(r0, r1, a - da, a + da, YP - 1, YO + 1, 20)
    s = s.fuse(*[cyl((r1 - r0) / 2, (*pxz((r0 + r1) / 2, a + t * da)[:1], YP - 1, pxz((r0 + r1) / 2, a + t * da)[1]), (pxz((r0 + r1) / 2, a + t * da)[0], YO + 1, pxz((r0 + r1) / 2, a + t * da)[1])) for t in (1, -1)])
    return s.translate(Vector(cx, 0, 0))


def along(pts, a, r0, r1):
    """Prism with its axis along the radius at the polar angle a: pts = (mm along the rim, y)."""
    return rot_y(extrude_xz(pts, r0, r1).rotate(Vector(0, 0, 0), Vector(1, 1, 1), -120), -a)


def rim_face(a):
    """mm by which the outer face of the rim falls back at the polar angle a: with the body level the wheel leans in at the bottom."""
    t = min(1.0, max(0.0, (A_LINE - (a if a < 90 else 180 - a)) / (A_LINE - A_RAMP)))
    return 2.6 * t * t * (3 - 2 * t)


def rim_section(d, groove):
    """(r, y) of the printed rim: flange and thin web in the plane of the plate's inner face, which the wheel's edge bends aside, and the lip in front of the light line."""
    _, b, c, e = R_RIM
    w, y = YP + T_WEB, YO - d
    f = min(2.0, (y - w) / 2.2)
    h = min(1.5, .8 * (y - w - f))
    q = lambda r, a, b_, x, z: [(x + r * math.cos(math.radians(t)), z + r * math.sin(math.radians(t))) for t in np.linspace(a, b_, 6)]
    out = [(R_FLANGE[0], w)] + q(f, -90, 0, b - f, w + f) + q(h, 180, 90, b + h, y - h) + q(h, 90, 0, e - h, y - h)
    return out + ([(e, YO - T_LIP), (c, YO - T_LIP), (c, YP)] if groove else [(e, YP)]) + [(R_FLANGE[0], YP)]


A_RIM, RIM_CUTS, G_CUT = -39.0, (25.0, 66.0, 114.0, 155.0), 1.2     # ends (and mirrored) and joints of the pieces, polar; mm between them
R_RIM_NUT = 233.5   # centre of the 229 to 238 mm thick flange. An arch-centred pocket cuts through the flexible web.
RIM_AT_ARCH = (22.6, 27.6, 35.5, 43.5, 53.5, 63.5, 68.5, 77.5, 86.0, 94.0, 102.5, 111.5, 116.5, 126.5, 136.5, 143.5, 152.6, 157.4)      # its screws through the arch
RIM_AT_PLATE, R_SCREW = (-36.5, -28.5, -19.5, -6.5, 0.0, 6.5, 200.0, 208.5, 216.5), 234.0        # and through the plate's end: none beside the arm's actuator, where the lugs of the belt panel hold it, nor where its detent balls pass by
RIM_OFF = (22.0, 45.5, 90.0, 134.5, 158.0)                          # polar direction in which each piece slides off, past plate, spokes and its neighbours
PANEL_AT, R_BUSH = ((194.0, 238.0, 158.0), (165.0, 235.0, 158.0), (150.0, 235.0, 134.5)), 3.7    # there bushes of the belt panel's screws pass through the flange to the metal, in slots along that way: a rim is changed without opening the body
RIM_BOSS = (4.3, 1.3)  # radius and height at the arm detents
H_BACKING, H_NUT = 3.3, 1.8  # rear land and thin nut thickness, mm


def plate_seat(angle):
    """Height and screw length. The rear seat takes the largest tilted load."""
    return (H_BACKING, 8) if angle > 180 else (RIM_BOSS[1], 6)

STRIP, STRIP_A = (285.0, 286.5), (-11.0, 191.0)  # behind the lip, outside the light line, 0.5 mm shy of the edge


def nut_at(a, r, y, o=0.0):
    """Thin nut M3, its inner face at y; o wider: its pocket."""
    x, z = pxz(r, a)
    return extrude_xz([(x + (3.175 + o) * math.cos(math.radians(60 * k)), z + (3.175 + o) * math.sin(math.radians(60 * k))) for k in range(6)], y - (1 if o else 0), y + H_NUT)


def at_polar(a, r, rad, y0, y1):
    x, z = pxz(r, a)
    return cyl(rad, (x, y0, z), (x, y1, z))


def no_hand(a, r=262.0, deep=.3):
    """Mark for "no hand here" on the inner face of the web, where one looks when reaching in from above: engraved, painted white."""
    L = lambda x0, z0, x1, z1, w: shapely.LineString([(x0, z0), (x1, z1)]).buffer(w)
    hand = shapely.unary_union([shapely.box(-2.6, -5.0, 2.6, 0.4).buffer(.6), *[L(x, 0, x * 1.25, z, .62) for x, z in ((-2.4, 3.9), (-.8, 5.2), (.8, 5.0), (2.4, 3.8))], L(-2.6, -3.0, -5.0, .2, .7)])
    bar = L(-5.9, 5.9, 5.9, -5.9, .7)
    g = shapely.unary_union([shapely.Point(0, 0).buffer(9.0).difference(shapely.Point(0, 0).buffer(7.7)), bar, hand.difference(bar.buffer(.6))])
    g = shapely.affinity.translate(shapely.affinity.rotate(g, a - 90, origin=(0, 0)), *pxz(r, a))
    return fuse(*[flat(p.simplify(.03), YP - 1, YP + deep) for p in g.geoms])


def strip(dr=.1):
    """Bond to the back of the lip with dr mm of tape. No recess ends in the PA12."""
    y, q = YP, YO - T_LIP - dr
    return revolve_y([(STRIP[0], y), (STRIP[1], y), (STRIP[1], q), (STRIP[0], q)]).intersect(sector(200, 300, *STRIP_A, y - 1, q + 1, 90))


def arch_root(inner, root, run=11., rise=3.):
    """Tangent transition from the arch land to the flexible annulus."""
    w = YP + T_WEB
    return (cq.Workplane("XY").moveTo(inner, YP).lineTo(inner, YO).lineTo(root, YO)
            .lineTo(root, w + rise)
            .bezier([(root, w + rise * .28), (root + run * .45, w), (root + run, w)], includeCurrent=True)
            .lineTo(root + run, YP).close().revolve(360, (0, 0), (0, 1)).val())


def nut_boss():
    """Quarter round from the nut land to the web, revolved around the bolt.
    Leave 0.4 mm radially between the tangent circle and the inner edge.
    """
    r, h = RIM_BOSS
    mid = h / math.sqrt(2)
    return (cq.Workplane("XY").moveTo(0, YP - h).lineTo(r, YP - h)
            .threePointArc((r + h - mid, YP - h + mid), (r + h, YP))
            .lineTo(0, YP).close().revolve(360, (0, 0), (0, 1)).val())


def rear_backing():
    """PA12 rear support with one smooth taper into the web in both directions."""
    from smooth_backing import backing
    return backing(R_FLANGE, YP, H_BACKING, 180. - A_RIM)


def rims():
    """Printed rim of the left plate, five pieces: the wheel's edge, which comes 9 mm inward in a hard tilted landing, bends its web aside instead of the plate."""
    y0, y1, (f0, f1) = YP - 9, YO + 1, R_FLANGE
    end = [cq.Wire.makePolygon([Vector(r * math.cos(math.radians(a)), y, r * math.sin(math.radians(a))) for r, y in rim_section(rim_face(a), False)], close=True) for a in np.linspace(A_LINE, A_RIM, 11)]
    q = cq.Solid.makeLoft(end, True)
    q = q.fuse(q.mirror("YZ"), revolve_y(rim_section(0, True)).intersect(sector(200, 300, A_LINE, 180 - A_LINE, y0, y1, 90)),
               arch_root(f0 + 1, f1).intersect(sector(200, 300, 20.4, 159.6, y0, y1, 60)))
    # The spring plungers pass between the six front lands during deployment.
    boss = nut_boss()
    q = q.fuse(rear_backing(), *[boss.translate(Vector(x, 0, z)) for x, z in
                                 (pxz(R_SCREW, a) for a in RIM_AT_PLATE if a < 180)])
    slot = lambda a, u, v: rot_y(box(200, R_SLOT + .4, YP + T_WEB, 70, u, v), -a)
    o = 237 * math.sin(math.radians(SPOKE_A - RIM_OFF[1]))           # the spokes at the sides are not radial
    q = q.cut(slot(90.0, -8.5, 4.5), slot(RIM_OFF[1], o - 7.6, o + 7.6), slot(RIM_OFF[3], -o - 7.6, 7.6 - o), *[no_hand(a) for a in (75.0, 105.0)], box(-8.5, 8.5, y0, y1, 200, 231.0), cyl(60.3, (-S.PIVOT_X, y0, 0), (-S.PIVOT_X, y1, 0)),
              *[at_polar(a, r, R_BUSH + .3, y0, y1).fuse(rot_y(box(-25, 0, y0, y1, -R_BUSH - .3, R_BUSH + .3), -u).translate(Vector(pxz(r, a)[0], 0, pxz(r, a)[1]))) for a, r, u in PANEL_AT], *[nut_at(a, R_RIM_NUT, YP, .1) for a in RIM_AT_ARCH], *[nut_at(a, R_SCREW, YP - plate_seat(a)[0], .1) for a in RIM_AT_PLATE])
    w = math.degrees(G_CUT / 2 / 285)
    e = (-60.0, *RIM_CUTS, 240.0)
    return [solid(max(q.intersect(sector(200, 300, a + w, b - w, y0, y1, 40)).Solids(), key=lambda v: v.Volume()).clean()) for a, b in zip(e, e[1:])]


D_POCKET = 3.0
POCKETS = [[(44, 72), (44, 103), (57, 97), (82, 80), (86, 66), (84, 54), (70, 50)], [(93, 72), (164, 60), (132, 50), (96, 48)], [(84, 40), (84, -22), (97, -22), (97, 30), (93, 40)],                     # side of the trunnion only: on the other one the arm's moment goes through
           [(86, -39), (97, -41), (122, -31), (122, -40), (112, -44), (88, -43)]]


def pockets():
    """Cutters on the inner face: 2 mm of 5 are enough there."""
    return [win(p, 6, y=(YP - 1, YP + D_POCKET)) for p in POCKETS] + [
        tube(21.0, 30.0, (S.PIVOT_X, YP - 1, 0), (S.PIVOT_X, YP + D_POCKET, 0))]


def spoke(p, q, w, w1=None):
    """Bar of the plate from p to q (x, z), w wide, at its end w1; edges towards the wheel broken by 1 mm."""
    p, q = Vector(p[0], 0, p[1]), Vector(q[0], 0, q[1])
    u = (q - p).normalized()
    f = lambda o, h: cq.Wire.makePolygon([Vector(0, y, 0) + Vector(-u.z, 0, u.x) * t + o for t, y in ((-h, YP), (h, YP), (h, YO - 1), (h - 1, YO), (1 - h, YO), (-h, YO - 1))], close=True)
    return cq.Solid.makeLoft([f(p, w / 2), f(q, (w1 or w) / 2)], True)


R_ARCH, W_ARCH, A_ARCH = 235.75, 13.5, 10.0          # arch on the outer face, carries the top of the rim between front and rear: middle, side, ends (deg), where the plate reaches in to it
T_ARCH, H_ARCH, W_SPOKE = 1.0, 15.0, ((12.0, 10.0), (9.0, 8.6))
SPOKE = lambda m: ((m * 80, 70), (m * 184.0, 215.4))
SPOKE_A = 48.5                        # where it passes under the arch
SPEC["plate_rim"] = dict(material="PA12, sintered (MJF or SLS), black", process="five pieces a side, each printed flat on its inner face; thin nuts M3 pressed into their pockets with a drop of glue", finish="as printed, dyed black", price=20.0,
                         qty_note="pieces 0 and 4 are mirror images, as 1 and 3")
SPEC["panel_bush"] = dict(material="aluminium tube 7.4 x 4.3 (turned), 1.7 and 5.1 mm long", process="turn, deburr", finish="plain", price=1.5)
SPEC["rim_nut"] = dict(pn="hexagon thin nut ISO 4035 M3, steel 04, zinc plated", supplier="fastener dealer", price=0.05)


def _arch_sector(ri, ro, a, b, y, h):
    # True arcs, unlike body.sector's polygonal approximation.
    return (cq.Workplane("XY").moveTo(ri, y).lineTo(ro, y)
            .lineTo(ro, y + h).lineTo(ri, y + h).close()
            .revolve(b - a, (0, 0), (0, -1)).val()
            .rotate((0, 0, 0), (0, 1, 0), -a))


# Open pockets close off torsional warping at each rib without a bonded lid.
# All radii are cut from the wheel side, with the same cutter and axial reach.
H_CROWN, ARCH_PITCH, ARCH_RIB, ARCH_OUTER = 20., 14., 1.15, 1.35
ARCH_MILL, ARCH_CORNER = 2.5, .4
ARCH_RISE = (18., 146.)
ARCH_END_WEB = 2.6


def arch_pockets():
    """Axial passes (start, end in degrees) in each raised span.

    Subdivide the intervals between rim screws into equal bays. A screw is
    at the middle of its bay, so only half a pitch is needed between the
    first transverse wall and the first screw. Limit the count by the
    required access for the head and the end mill diameter.
    """
    mm = math.radians(1.) * R_ARCH
    a, b = ARCH_RISE
    supports = [(a, ARCH_END_WEB / 2), (48.52, 1.6), (90., 4.5),
                (131.48, 1.6), (b, ARCH_END_WEB / 2)]
    for (lo, left), (hi, right) in zip(supports, supports[1:]):
        start, stop = lo + left / mm, hi - right / mm
        heads = [x for x in RIM_AT_ARCH if start < x < stop]
        divisions = [start]
        for x, y in zip([start] + heads, heads + [stop]):
            end = x == start or y == stop
            gap = (y - x) * mm
            n = max(1, round(gap / ARCH_PITCH + .5 * end))
            minimum = ARCH_RIB + max(2 * ARCH_MILL, 7.7)
            while n > 1 and gap / (n - .5 * end) < minimum:
                n -= 1
            pitch = (y - x) / (n - .5 * end)
            divisions.extend(x + (i + (1. if x == start else .5)) * pitch
                             for i in range(n - end))
        divisions.append(stop)
        for x, y in zip(divisions, divisions[1:]):
            l = x + (ARCH_RIB / (2 * mm) if x > start else 0.)
            r = y - (ARCH_RIB / (2 * mm) if y < stop else 0.)
            if (r - l) * mm <= 2.15 * ARCH_MILL:
                raise ValueError(f"short pocket {l:g} to {r:g}")
            if any(min(t - l, r - t) * mm < 3.1 for t in heads if x <= t <= y):
                raise ValueError(f"rim screw at a transverse web {l:g} to {r:g}")
            yield l, r


def _arch():
    lo, hi = R_ARCH - W_ARCH / 2, R_ARCH + W_ARCH / 2
    shape = _arch_sector(lo, hi, A_ARCH, 180. - A_ARCH, YO, H_ARCH)
    half = math.degrees(ARCH_END_WEB / (2 * R_ARCH))
    a, b = ARCH_RISE[0] - half, ARCH_RISE[1] + half
    crown = _arch_sector(lo, hi, a, b, YO + H_ARCH, H_CROWN - H_ARCH)
    # The two original panel seats retain a 15 mm height. Leave a 1.5 degree
    # land at each end so the cutter cannot run into the end fillets.
    land = math.degrees(math.asin(4.5 / 235.))
    sides = [(A_ARCH + 1.5, a), (b, 150. - land),
             (150. + land, 165. - land), (165. + land, 180. - A_ARCH - 1.5)]
    tools = []
    floor = YO + T_ARCH
    for start, stop in [*sides, *arch_pockets()]:
        outside = ARCH_OUTER if a < start < b else T_ARCH
        tool = _arch_sector(lo + T_ARCH, hi - outside, start, stop, floor, H_CROWN + 1.)
        tool = solid(tool.fillet(ARCH_MILL, [e for e in tool.Edges() if e.BoundingBox().ylen > H_CROWN]))
        tool = solid(tool.fillet(ARCH_CORNER, [e for e in tool.Edges() if abs(e.Center().y - floor) < 1e-5]))
        tools.append(tool)
    shape = solid(shape.fuse(crown).clean().cut(*tools).clean())
    c, s = pxz(1., 10.)
    plane = cq.Plane(origin=(225*c, 0, 225*s), xDir=(-s, 0, c), normal=(-c, 0, -s))
    cut = (cq.Workplane(plane).moveTo(-2, 67.).lineTo(0, 67.)
           .bezier([(6., 67.), (7., 80.), (12., 80.)], includeCurrent=True)
           .lineTo(12., 85.).lineTo(-2., 85.).close().extrude(-25.).val())
    return solid(shape.cut(cut, cut.mirror("YZ")).clean())


def with_arch(plate):
    """Mill the side plate and open-channel arch as one piece before drilling."""
    shape = solid(plate.fuse(_arch()).clean())
    edges = []
    for e in shape.Edges():
        u, v = e.startPoint(), e.endPoint()
        if abs(u.y - 65.) > 1e-5 or abs(v.y - 65.) > 1e-5:
            continue
        if e.geomType() == "CIRCLE" and abs(e.arcCenter().x) + abs(e.arcCenter().z) < 1e-5:
            if min(abs(e.radius() - r) for r in (229., 242.5)) < 1e-5 and e.Length() < 50.:
                edges.append(e)
        elif e.geomType() == "LINE" and abs(e.Length() - 13.5) < 1e-5:
            if all(abs(math.degrees(math.atan2(p.z, abs(p.x))) - 10.) < 1e-5 for p in (u, v)):
                edges.append(e)
    if len(edges) != 12:
        raise ValueError(f"expected 12 root edges on the complete plate, found {len(edges)}")
    # The clearance to the outer lip limits the outer radius. The inside of
    # each spoke is accessible to a larger corner cutter from the wheel side.
    inner = [e for e in edges if e.geomType()=="CIRCLE" and
             abs(e.radius()-229.) < 1e-5 and e.Center().z>100.]
    if len(inner)!=3:
        raise ValueError(f"{len(inner)} inside spoke roots")
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    import cadquery as cq
    tool = BRepFilletAPI_MakeFillet(shape.wrapped)
    for e in edges:
        tool.Add(3.0 if e in inner else 1.25, e.wrapped)
    joined = solid(cq.Shape.cast(tool.Shape()))
    if not joined.isValid():
        raise ValueError("invalid multi-radius plate")
    return joined


def side_plate(trim=None, *, blank_radius=None, crown=None):
    """Left plate. Webs run between the screws of pan, deck, packs and arms; full metal where a converter or a resistor gives off its heat."""
    if trim is not None and blank_radius is not None:
        raise ValueError("specify one plate envelope")
    radius = R_PLATE if blank_radius is None else blank_radius
    piv = arc(66.0, -60, 60, 20, (S.PIVOT_X, 0))
    core = hull2d(piv + [(-x, z) for x, z in piv] + [(sx * 176, S.BELLY_Z) for sx in (1, -1)] + [(sx * 72, 92) for sx in (1, -1)])
    s = extrude_xz(core, YP, YO).fuse(cyl(R_HEAT, (0, YP, 0), (0, YO, 0)).intersect(box(-81, 81, 0, 99, 90, 200)))      # a crown for the heat of the computer (left) and of the converters (right)
    for m in (1, -1):
        end = [(150.0, S.BELLY_Z), (178.0, S.BELLY_Z)] + arc(256.0, -44, 20, 22) + [(204, 74), (150, 40)]
        s = s.fuse(extrude_xz([(m * x, z) for x, z in end], YP, YO))
        s = s.fuse(spoke(*SPOKE(m), *W_SPOKE[0]))
    s = s.fuse(spoke((0, 70), (0, 279), *(W_SPOKE[1] if crown is None else crown)))
    s = s.fuse(extrude_xz(hull2d(arc(13.6, 0, 350, 24, REST) + [(-68, 98), (-70, 84), (-95, 80)]), YP, YO), extrude_xz(hull2d([(66, 84), (66, 98), (89, 89), (92, 81)]), YP, YO))      # under the folded arm's rest; closes the notch between crown and web
    w = pockets()
    for m in (1, -1):
        w += [win([(6, -162), (6, -104), (64, -104), (64, -162)], 6, m), win([(76, -159), (76, -92), (108, -92), (160, -148), (160, -159)], 6, m), cyl(10.0, (m * P_X[0], YP - 1, P_X[1]), (m * P_X[0], YO + 1, P_X[1]))]
    w += [win([(-170, -97), (-179, -86), (-189, -78.6), (-214.4, -69.8), (-210.4, -81.0), (-204, -96.0)], 6)]      # 8 mm beside the deck's ends, on which the plate leans; it ends 2 mm before the seat of the printed rim. None in front: the strip outside it yielded when the wheel's edge pushed on the rim
    w += [win([(109, -69), (109, -55), (128, -55), (137, -69)], 6)]        # only on the trunnion's side: on the actuator's side everything goes through here
    w += [cyl(42.0, (-S.PIVOT_X, YP - 1, 0), (-S.PIVOT_X, YO + 1, 0))]                                       # behind the arm actuator: cable, air
    w += [kidney(S.PIVOT_X, 36, 56, a, 38) for a in (120, 240)]                                           # none towards the rim, whose flange needs the whole end of the plate
    w += [win([(104, -9), (126, -9), (122, 24), (104, 24)])]
    w += [post_insert(sg, 0) for sg in (1, -1)]                                                               # M6 of the posts of the pack
    w += [cyl(3.5, (m * X_BOLT, YP - 1, Z_KNOB), (m * X_BOLT, YO + 1, Z_KNOB)) for m in (1, -1)]              # bolts of the drawers
    w.append(cyl(300, (0, YP - 1, 0), (0, YP + T_WEB + .1, 0)).cut(cyl(R_FLANGE[0] - .2, (0, YP - 2, 0), (0, YO, 0)), cyl(60.0, (-S.PIVOT_X, YP - 2, 0), (-S.PIVOT_X, YO, 0))))      # seat of the printed rim, not where the ring of the arm stands
    if trim is not None:
        envelope = trim.envelope(YP, YP + T_WEB + .1, YO)
        return solid(s.cut(*w).intersect(envelope).clean())
    h = 1.5                                                         # the web of the rim bends about this edge
    e = [(radius - h + h * math.sin(math.radians(t)), YP + T_WEB + .1 + h - h * math.cos(math.radians(t))) for t in range(0, 91, 15)]
    return solid(s.cut(*w).intersect(rot_y(revolve_y([(0, YP), (radius - h, YP)] + e + [(radius, YO), (0, YO)]), 90)).clean())      # turned: its seam falls where the plate is cut off, a face over the seam cannot be meshed


PAN_X = (-140.0, -120.0, -70.0, 0.0, 70.0, 120.0, 140.0)          # the last two share what the leaning plate pulls at the end of the flange
DECK_X = (-138.0, -120.0, -70.0, 0.0, 70.0, 120.0, 138.0)


FLANGE = {"pan": 150.0, "deck": 150.0}   # |x| of its ends: the plates lean on them in a landing, further out with less force (calc_drop.py)
BEND = {"pan": (TP, 1.5, ZB[0])}          # thickness, inner radius, underside
RELIEF = {"pan": 2.5}       # radius
OFF = 1.5                              # mm between the plates and the sheets beyond their flanges. In a hard landing the plates lean over: on these ends they pushed with 1 kN and bent the last band of sheet beside the bend (calc_drop.py)
EAR = {"pan": (32.0, 6.0)}                     # beyond |x| 150 a sheet is there only from this |y| outwards, beside the plates; radius of the inner corner


def relief(n, more=0.0):
    """Round relief beside the end of a flange (at +x, +y), without which the brake would tear the sheet: it ends in a half circle inside the bend line. more: wider by this, for what lies under the sheet."""
    end, ro, z, r = FLANGE[n], BEND[n][0] + BEND[n][1], BEND[n][2], RELIEF[n]
    c, y = end + r, YP - ro
    return fuse(box(end - more, end + 2 * r + more, y, YP + 1, z - 9, z + 9), cyl(r + more, (c, y, z - 9), (c, y, z + 9)))


def bent(n, top):
    """Sheet between the plates with a flange up to `top` on both sides, |x| to FLANGE; bends with the inner radius ri."""
    (t, ri, z0), a, end = BEND[n], X_END[n], FLANGE[n]
    ro = ri + t
    c = lambda r: cyl(r, (-end, YP - ro, z0 + ro), (end, YP - ro, z0 + ro))
    f = box(-end, end, YP - ro, YP, z0, z0 + ro).intersect(c(ro)).cut(c(ri)).fuse(box(-end, end, YP - t, YP, z0 + ro, top))
    corner = [box(*sorted((m * (end - 4), m * (end + 1))), YP - t - 1, YP + 1, top - 4, top + 1).cut(cyl(4.0, (m * (end - 4), YP - t - 1, top - 4), (m * (end - 4), YP + 1, top - 4))) for m in (1, -1)]
    f = f.cut(*corner)
    r = relief(n)
    gap = [box(-end, end, YP - ro, YP + 1, z0 - 1, z0 + t + 1), r, r.mirror("YZ"), *[box(*sorted((m * end, m * 200)), YP - OFF, YP + 1, z0 - 1, z0 + t + 1) for m in (1, -1)]]
    s = box(-a, a, -YP, YP, z0, z0 + t).cut(*gap, *map(c2, gap))
    return s.fuse(f, c2(f))


def belly_pan():
    return solid(bent("pan", RUNNER[1] + .5).cut(*_ends("pan")).clean())


def _ends(n):
    y, r = EAR[n]
    c = fuse(box(150 + r, 170, -y, y, -200, -70), box(150, 170, r - y, y - r, -200, -70), *[cyl(r, (150 + r, m * (y - r), -200), (150 + r, m * (y - r), -70)) for m in (1, -1)])
    return [c, c.mirror("YZ")]


RAIL = 7.0
DECK_BOLT = dict(grade="10.9", T=2.9, tap_first_wall=True, head="FHCS", L=12)  # keep the lower preload on the aluminium


def deck():
    """Constant YZ section through the last pair of bolts. No relief cut or overhanging ear."""
    a, (lo, hi), top = FLANGE["deck"], ZD, -72.0
    outside, inside = 7., 4.
    y = YP - RAIL
    s = solid(box(-a, a, -YP, YP, lo, top).cut(box(-a-1, a+1, -y, y, hi, top+1)))
    for z, r in ((lo, outside), (hi, inside)):
        edges = [e for e in s.Edges() if abs(e.Center().z - z) < 1e-6 and abs(e.Length() - 2*a) < 1e-6]
        assert len(edges) == 2
        s = solid(s.fillet(r, edges))
    return solid(s.cut(*[extrude_xz(rrect((a + b) / 2, 0, b - a, 76, 6.0), 70, 99).rotate(Vector(0, 0, 0), Vector(1, 0, 0), -90) for a, b in ((-122, -96), (-78, -8), (8, 78), (96, 122))]).clean())


# ------------------------------------------------------------------------------------------------ ring between the two drive actuators: with it they are one stiff axle through both plates
RING_R, RING_F, RING_SH, RING_T = (48.2, 58.0), 6.0, 0.3, 2.3          # outside the rear covers (r 47), under the rack of the mast; thickness of its two flanges; shims at the left drive; N m on its screws
RING_Y = I.DRIVE_O + S.RS04["rear_mount"]          # 21: rear mounting face of the drives
SPEC["drive_ring"] = dict(material="6061-T6", process="turn, mill 8 posts with 4 lugs, two notches for the connectors, drill 20, tap 8 x M4", finish="clear anodise, both faces skimmed in one setup", price=95.0, fit="length 41.7 +-0.03, faces parallel within 0.02; 123.9 -0.1 over the lugs, the pads in the mast box leave 124 between them",
                          tool="hex key 3 mm with its short leg cut to 18 mm", note="all 20 screws are tightened from outside through the windows, on the bench, both drives lying in an angle section")
SPEC["mast_pin"] = dict(pn="DIN 7979-D 8 m6 x 20, hardened, inner thread M5", supplier="fastener dealer", price=0.9, verified=False, source="standard part; pulled out with an M5 screw", note="holes 8 H7 through wall and lug in one pass, the box screwed on")
SPEC["ring_shim"] = dict(material="stainless 1.4301 shim, 0.1 and 0.2 mm (order four of 0.1, two of 0.2)", process="laser cut", finish="deburred", price=9.0, note="as many as the measured length asks for: assembly step A")


LUG_Z, LUG_A, MAST_AT = (28.7, 41.0), (28.2, 42.0), (13.0, 34.2)      # lugs at the posts at 36 deg, clear of the way of the screws in the windows; y, z of the screws of the mast box in them
PIN_R, PIN_L = 4.0, 20.0
X_LUG = XB[0] - 2.0                    # face of the lugs; the walls of the mast box are doubled there
WIDE = {0: (2.5, -2), 9: (2, -2.5), 4: (2.5, -2), 5: (2, -2.5), 1: (2.5, 0), 8: (0, -2.5), 3: (0, -2.5), 6: (2.5, 0)}      # deg that the windows beside the lugs give up to the posts


def drive_ring():
    """Two flanges and eight posts. The screws of the left and of the right drive sit in pairs, 6 deg apart, in the windows between the posts. Where the connector of a drive comes out there is no post
    and its flange is open. Shims at the left drive bring drives and ring to the length that the frame has between its plates: else a wrong length would bend the plates (calc_drop.py)."""
    (a, b), y, f = RING_R, RING_Y, RING_F
    s = tube(a, b, (0, -y, 0), (0, y - RING_SH, 0))
    p = [pxz(b - 2, LUG_A[1] - .5), pxz(b, LUG_A[1]), (X_LUG, LUG_Z[1]), (X_LUG, LUG_Z[0]), pxz(b, LUG_A[0]), pxz(b - 2, LUG_A[0] + .5)]
    s = s.fuse(*[extrude_xz([(m * u, n * v) for u, v in p], -y, y - RING_SH) for m in (1, -1) for n in (1, -1)])
    return solid(s.cut(*[_window(k) for k in range(10)], *_notches(), *[mast_pin(m, n) for m in (1, -1) for n in (1, -1)]).clean())


def _window(k):
    """Milled from outside, corners R 2: the heads (r 3.8) sit 2.2 mm from the posts, beside the fillet."""
    a0, a1 = 6 + 36 * k + WIDE.get(k, (0, 0))[0], 30 + 36 * k + WIDE.get(k, (0, 0))[1]
    m = math.radians((a0 + a1) / 2)
    d, t = Vector(math.cos(m), 0, math.sin(m)), Vector(-math.sin(m), 0, math.cos(m))
    p = [d * 40 + t * u + Vector(0, v, 0) for u, v in rrect(0, 0, 2 * 53 * math.sin(math.radians(a1 - a0) / 2), 2 * (RING_Y - RING_F), 2.0)]
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(p, close=True)), d * 24)


def mast_pin(m, n):
    """Between the two screws of a lug, flush with the wall of the mast box: takes what their friction does not."""
    return cyl(PIN_R, (m * (XB[1] - PIN_L), 0, n * MAST_AT[1]), (m * XB[1], 0, n * MAST_AT[1]))


def _notches():
    n = box(1.5, 20.5, -RING_Y + RING_F - .1, RING_Y + 1, -70, -40)                                   # connector of the left drive at the bottom, that of the right one at the top
    return n, n.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180)


def ring_shim():
    return solid(tube(*RING_R, (0, RING_Y - RING_SH, 0), (0, RING_Y, 0)).cut(*_notches()).clean())


def drive_axle(k):
    """Called by wheel.py: the ring stands in the drives' space and is bolted to nothing else."""
    k.add("drive_ring", drive_ring(), render="alu", rho="al")
    k.add("ring_shim", ring_shim(), render="steel", rho="ss")
    for t, sg in (("F", 1), ("R", -1)):
        for i in (0, 1):
            k.add(f"mast_pin_{t}{i}", mast_pin(sg, 1 - 2 * i), key="mast_pin", render="steel", mass=0.0065, kind="cots")
            k.link(f"mast_pin_{t}{i}", "drive_ring", "press fit H7/m6")
    for sg, s in ((1, "L"), (-1, "R")):
        for i, h in enumerate(rs04_rear_holes((0, sg * I.DRIVE_O, 0), (0, sg, 0), I.DRIVE_X[sg])):
            k.screw(f"ring_screw_{s}{i}", 4, (h.x, sg * (RING_Y - RING_F), h.z), (0, sg, 0), ["drive_ring", *(["ring_shim"] if sg > 0 else []), f"drive_{s}"], grade="8.8", max_engage=6.0, L=12, tool_len=18, T=RING_T, step="A drives on the bench")


P_PRINT = 30.0                         # MPa under a screw head or washer on a printed part: sets its torque, not the strength of the screw (M4 with washer 1.1 N m)


# A press nut stands 2 mm out behind the sheet: every screw reaches through all of it, but for the pan (3 of its 3.4 mm), where the drawers pass
def frame(k):
    k.both("plate", with_pack_lands(with_arch(side_plate())), "LR", rho="al7075")
    k.add("belly_pan", belly_pan(), rho="al")
    k.add("deck", deck(), rho="al7075")
    for i, q in enumerate(rims()):
        for t, f, m in (("L", q, 1), ("R", c2(q), -1)):
            k.add(f"plate_rim_{t}{i}", f, key="plate_rim", render="nylon", rho="pa12", way=(m * pxz(1, RIM_OFF[i])[0], 0.0, pxz(1, RIM_OFF[i])[1]))
    kw = dict(tags="LR", tool_len=60, step="B11 rims")                                                    # held by thin nuts in the print, reached from outside with the wheel off
    for i, a in enumerate((*RIM_AT_ARCH, *RIM_AT_PLATE)):
        top, p = i < len(RIM_AT_ARCH), sum(a > c for c in RIM_CUTS)
        r = R_RIM_NUT if top else R_SCREW
        x, z = pxz(r, a)
        k.both(f"rim_nut{i}", nut_at(a, r, YP - (0 if top else plate_seat(a)[0])), "LR", key="rim_nut", render="steel", rho="steel", kind="fastener")
        k.link2(f"rim_nut{i}_{{s}}", f"plate_rim_{{s}}{p}", "pressed into its pocket, a drop of glue", "LR")
        k.screw2(f"rim_screw_{{s}}{i}", 3, (x, YO + (T_ARCH if top else 0), z), (0, -1, 0), ["plate_{s}", f"plate_rim_{{s}}{p}", f"rim_nut{i}_{{s}}"], head="BHCS" if top else "FHCS", L=6 if top else plate_seat(a)[1], max_engage=H_NUT, T=.3, **kw)      # 0.3 N m: 28 MPa on the print under a nut
    kw = dict(end="pem", head="FHCS", grade="8.8", step="B1 frame", tool_len=60)
    f = lambda n, x, z, m, y=1: k.screw2(n, 4, (x, y * YO, z), (0, -y, 0), ["plate_{L}" if y > 0 else "plate_{R}", m], tags="LR", **kw)
    for i, x in enumerate(PAN_X):
        f(f"pan_screw_{{s}}{i}", x, -169.0, "belly_pan")
    for i, x in enumerate(DECK_X):
        k.screw2(f"deck_screw_{{s}}{i}", 4, (x, YO, -79.), (0, -1, 0), ["plate_{L}", "deck"],
                 tags="LR", step="B1 frame", tool_len=60, **DECK_BOLT)


# ------------------------------------------------------------------------------------------------ battery packs (left)
CELL = dict(d=21.25, h=70.6, m=0.070)
RC = (174.3, 196.3, 218.3)             # three concentric rows; a radial triple is one parallel group, the 13 groups follow each other along the arc
PITCH = math.degrees(2 * math.asin(22.4 / 2 / RC[0]))
TH = [-90.0 + (k - 6) * PITCH for k in range(13)]
T_POST, T_FLOOR, PACK_ANGLE = 1.0, .60, 48.9
Y_CELL = 67.5                          # inner end of the cells; stack: insulated 7075 floor, silicone, nickel-copper strip, holder, cells, holder, strip, cover
LUG = ((172.0, 8.0, 7.5), (220.0, 8.0, 7.5))                          # end lugs: radius, distance from the end, corner radius
Z_BMS = (-150.0, -136.0)

SPEC.update({
    "cells": dict(pn="Samsung SDI INR21700-50S", supplier="nkon.nl / akkuteile.de", price=4.9, qty=39, verified=True, url="https://nkon.nl/en/samsung-inr21700-50s-5000mah-35a-stock.html",
                  source="Samsung data sheet copy + dealers: 21.25 x 70.6 max, 70 g, 5.0 Ah, 25 A continuous (35 A with temperature cut-off)"),
    "bms": dict(pn="Daly smart BMS NMC 13S 60 A (CAN, RS485, UART)", supplier="Daly", price=48.0, verified=True, url="https://manuals.plus/asin/B0CXM5Y78Y",
                source="manual: 123 x 65 x 14 mm, 0.17-0.21 kg, 60 A; charge current 30 or 60 A depending on the listing, 30 assumed"),
    "pack_fuse": dict(pn="Littelfuse 4998060.M-M6 (MIDI 70 V, 60 A)", supplier="Littelfuse / Mouser", price=6.0, verified=False, source="data sheet for the ratings; length and hole distance from the 32 V MIDI family"),
    "pack_floor": dict(material="7075-T651, certified yield 430 MPa minimum", process="CNC mill one piece, support thin web during finishing, 0.60 web between 4.2 end flanges", finish="anodise and prime to bonding procedure", price=86.0),
    "pack_insulation": dict(material="dielectric polyimide film with adhesive, installed thickness 0.10", process="die cut, roll onto floor", finish="inspect and test per BATTERY.md", price=6.0),
    "pack_bond": dict(pn="Flexible structural resin, 2K with primer", supplier="to qualify per BATTERY.md", verified=False, price=4.0, source="joint specification, no supplier test results"),
    "pack_frame": dict(material="PA12 FR (PA 2210 FR, UL94 V-0)", process="SLS print, 1.6 mm wall", finish="dyed black", price=66.0),
    "pack_window": dict(material="clear polycarbonate sheet 1.5 mm, UL94 V-0 (Tuffak FI)", process="routed", finish="none, bonded into the rebate (clear neutral silicone)", price=14.0,
                        source="maker: Tuffak FI is V-0 at 1.52 mm; Exolon FR only from 2 mm, too thick here"),
    "holder": dict(material="PC-ABS FR", process="FDM print, 5 mm", finish="none", price=9.0),
    "post_insert": dict(material="steel 1.0715 (11SMn30) or better, 11 round", process="turn, flange 11 x 2.4, barrel 8 r6 x 2.6, M6 through", finish="zinc", price=4.0, note="sits flush with the inside of the plate, before the pan"),
    "pack_post": dict(material="7075-T6 rod 12", process="turn, foot 12 x 1 with M6 x 4.6 outside, M4 x 12 inside, cross hole 2.5 for a pin to turn it", finish="clear anodise", price=9.0, note="stays on the plate, with thread lock; guides the pack when it goes on"),
    "pack_ring": dict(material="PEEK film 0.4", process="punch 12 x 9.2", finish="none", price=1.0, note="keeps the foot of the post, which is on the frame, away from the cells"),
    "pack_liner": dict(material="PEEK rod 14", process="turn", finish="none", price=11.0, fit="bonded into window and outer holder with structural epoxy; 0.2 longer than the post, so that the screw clamps the pack"),
    "strips": dict(material="copper 0.3 mm + nickel 0.2 mm", process="laser cut (ladder with a slot at every weld), spot welded to the cells", finish="none", price=11.0),
    "sbs": dict(pn="Anderson SBS50 (housing with contacts)", supplier="Mouser / TE dealers", price=9.0, verified=True, source="Anderson data sheet: 55.9 x 36.1 x 16.5, 84.8 mated, 50 A, hot plug, touch safe, genderless"),
})


def pack_outline(o, lugs=False):
    """Prism y 0 ... 1 of the pack, o inside its outer surface."""
    a = PACK_ANGLE - math.degrees(o / 196.0)
    s = sector(160.3 + o, 231.6 - o, -90 - a, -90 + a, 0, 1, 48)
    zf = -133.6 - o
    x = math.sqrt((160.3 + o) ** 2 - zf ** 2) + 2
    s = s.fuse(extrude_xz([(-x, zf), (x, zf)] + [(x, -160.3 - o - 4), (-x, -160.3 - o - 4)], 0, 1).cut(cyl(0.1, (0, 0, 900), (0, 1, 900))))
    if lugs:
        for sg in (1, -1):
            s = s.fuse(extrude_xz(hull2d([q for r, d, c in LUG for q in arc(c - o, 0, 360, 24, lug(sg, r, d))] + [pxz(166, -90 + sg * 47), pxz(226, -90 + sg * 47)]), 0, 1))
    return solid(s.clean())


def lug(sg, r, d):
    return pxz(r, -90 + sg * (PACK_ANGLE + math.degrees(d / r)))


PACK_LAND = 2.0  # extra depth on the inside, within the former M4 press nut envelope
PACK_M4 = dict(end="tap", grade="10.9", T=2.7, washer=True, L=11.2)  # M4 x 12 with 0.8 washer. Calibrate for preload per BATTERY.md


def with_pack_lands(plate):
    """Four integral lands, turned profile Ø6.8 with R0.5 out to Ø7.8."""
    r, f = 3.4, .5
    mid = f / math.sqrt(2.)
    land = (cq.Workplane("XY").moveTo(0., YP - PACK_LAND).lineTo(r, YP - PACK_LAND)
            .lineTo(r, YP - f).threePointArc((r+f-mid, YP-f+mid), (r+f, YP))
            .lineTo(0., YP).close().revolve(360., (0., 0.), (0., 1.)).val())
    locations = [lug(sign, radius, offset) for sign in (1, -1) for radius, offset, _ in LUG]
    return solid(plate.fuse(*(land.translate(Vector(x, 0., z)) for x, z in locations)).clean())


def post_insert(sg, r0=3.0):
    """Steel thread for the M6 of a post, pressed in from inside, flush: 4.6 mm of thread in the plate itself give way under preload and landing together (calc_modules.py)."""
    x, z = thru(sg)
    s = cyl(4.0, (x, YP, z), (x, YO, z)).fuse(cyl(5.5, (x, YP, z), (x, YP + 2.4, z)))
    return s if not r0 else solid(s.cut(cyl(r0, (x, YP - 1, z), (x, YO + 1, z))).clean())


def thru(sg):
    """Middle of the gap between four cells where a post passes through the pack: 10.6 mm wide there."""
    return pxz((RC[0] + RC[1]) / 2, -90.0 + sg * 3.5 * PITCH)


def prism(s, y0, y1):
    """Unit prism (y 0 ... 1) stretched to y0 ... y1."""
    w = cq.Workplane(obj=s).faces("<Y").wires().vals()
    f = cq.Face.makeFromWires(w[0], w[1:])
    return cq.Solid.extrudeLinear(f, Vector(0, y1 - y0, 0)).translate(Vector(0, y0, 0))


def cells(d=CELL["d"], a=.3, b=.3):
    return [cyl(d / 2, (x, Y_CELL + a, z), (x, Y_CELL + CELL["h"] - b, z)) for r in RC for x, z in [pxz(r, t) for t in TH]]


def holder(y, lip):
    """5 mm: pockets 4 mm deep around the cell ends, 1 mm lip (lip = -1 toward the plate) with channels in which the strips lie flat on the cells. The lip ends inside the ledge that holds the window."""
    s = sector(162.5, 229.6, -90 - 47.9, -90 + 47.9, y, y + 5, 48)
    a, b = (y + 1, y + 6) if lip < 0 else (y - 1, y + 4)
    s = s.cut(*[cyl(CELL["d"] / 2 + .12, (x, a, z), (x, b, z)) for r in RC for x, z in [pxz(r, t) for t in TH]])
    s = s.cut(*[cyl(8.6, (x, y - 1, z), (x, y + 6, z)) for r in RC for x, z in [pxz(r, t) for t in TH]])
    y0 = y if lip < 0 else y + 4
    s = s.cut(*[extrude_xz(list(g.exterior.coords)[:-1], y0 - .5, y0 + 1.0) for g in ladder(lip < 0, .6, False)])
    lip_ = extrude_xz([(-260, -260), (260, -260), (260, 0), (-260, 0)], *((y - 1, y + 1) if lip < 0 else (y + 4, y + 6)))
    s = s.cut(lip_.cut(prism(pack_outline(4.25), y - 2, y + 7)))
    d = PITCH / 2
    return solid(s.cut(*[cyl(3.6, (x, y - 1, z), (x, y + 6, z)) for r in ((RC[1] + RC[2]) / 2,) for x, z in [pxz(r, t + d) for t in TH[:-1]]], *[cyl(4.55, (x, y - 1, z), (x, y + 6, z)) for x, z in map(thru, (1, -1))]))


W_RUNG, W_TIE, T_CU, T_NI = 8.0, 4.0, 0.3, 0.2                        # rungs carry the current from group to group, ties keep the three cells of a group level


def ladder(first, g=0.0, slots=True):
    """Outlines (x, z) of the interconnect on one side: single at one end, then pairs of groups; a pad with a slot at every weld."""
    out = []
    for a, b in ([(0, 0)] if first else []) + [(k, k + 1) for k in range(1 if first else 0, 12, 2)] + ([] if first else [(12, 12)]):
        ln = shapely.LineString
        q = [shapely.Point(pxz(r, TH[k])).buffer(5.6 + g) for k in {a, b} for r in RC]
        q += [ln([pxz(RC[0], TH[k]), pxz(RC[2], TH[k])]).buffer(W_TIE / 2 + g, cap_style="flat") for k in {a, b}]
        q += [ln([pxz(r, TH[a]), pxz(r, TH[b])]).buffer(W_RUNG / 2 + g, cap_style="flat") for r in RC] if b > a else [ln([pxz(RC[0], TH[a]), pxz(RC[2], TH[a])]).buffer(W_RUNG / 2 + g, cap_style="flat")]
        u = shapely.unary_union(q)
        if slots:                                                   # along the current: the weld pulse goes through the cell, the current passes on both sides
            for k in {a, b}:
                t = pxz(3.4, TH[k] + (90 if b > a else 0))
                u = u.difference(shapely.unary_union([ln([(x - t[0], z - t[1]), (x + t[0], z + t[1])]).buffer(.6) for x, z in [pxz(r, TH[k]) for r in RC]]))
        out.append(u)
    return out


def strips(first, y):
    """The interconnect as sheet metal: copper with nickel on it, 0.5 mm."""
    f = [extrude_xz(list(g.exterior.coords)[:-1], y, y + T_CU + T_NI).cut(*[extrude_xz(list(h.coords)[:-1], y - 1, y + 2) for h in g.interiors]) for g in ladder(first)]
    return compound([q for s in f for q in s.Solids()])


BOND = "bonded: a ring of 2K adhesive 3 mm high on the wall of each pocket, none on the cell's end (vent)"      # carries the shear between the holders in a landing; the pack is replaced as a whole
H_LUG, T_BOND = 4.2, .25
PACK_PRE_MIN, PACK_PRE_MAX = 3450., 4100.    # N retained through life and maximum installed, qualification required
PACK_PRE_TARGET = 3750.                  # N on a directly instrumented stack, torque alone is insufficient
BOND_RHO = 1.10e-6                           # kg/mm³ including primer


def pack_clamp_note():
    return (f"measure {PACK_PRE_TARGET/1000:.2f} kN, "
            f"{PACK_M4['T']:g} N m for calibration only per BATTERY.md")


def pack_base():
    """One-piece metal tray. The resin bed turns up the two radial end faces, clear of the washer seats."""
    y, f, h = YO + T_FLOOR, pack_outline, YO + H_LUG
    stock = prism(f(0, True), YO, h)
    pocket = prism(f(-T_BOND), y, h + 1)
    floor = stock.cut(pocket).clean().cut(*[cyl(6.05, (x, YO - 1, z), (x, YO + 3, z)) for x, z in map(thru, (1, -1))])
    bed = prism(f(0), y, y + T_BOND).cut(prism(f(1.6), y - 1, y + 1))
    ends = prism(f(0, True), y, h).intersect(prism(f(-T_BOND), YO, h + 1)).cut(prism(f(0), YO, h + 1))
    return solid(floor), solid(bed.fuse(ends).clean())


def packs(k):
    y0, yt, tw = YO, 141.3, 1.5                                     # top: 1.1 mm and more under the straps of the wheel's disc in the hardest tilted drop (calc_room.py)
    ol = lambda o, l=False: pack_outline(o, l)
    floor, bed = pack_base()
    k.both("pack_floor", floor, "LR", render="alu", rho="al7075")
    insulation = prism(ol(1.9), y0 + T_FLOOR, y0 + T_FLOOR + .10)
    insulation = solid(insulation.cut(*[cyl(6.2, (x, y0 - 1, z), (x, y0 + 2, z)) for x, z in map(thru, (1, -1))]))
    k.both("pack_insulation", insulation, "LR", render="orange", mass=insulation.Volume()*1.42e-6, kind="consumable")
    k.link2("pack_insulation_{s}", "pack_floor_{s}", "fully bonded per BATTERY.md", "LR")
    k.both("pack_bond", bed, "LR", render="nylon_light", mass=BOND_RHO * bed.Volume(), kind="consumable")
    c = prism(ol(0), y0 + T_FLOOR + T_BOND, yt).cut(prism(ol(1.6), y0 + T_FLOOR, yt - 2.7), prism(ol(4.0), yt - 4, yt + 1), prism(ol(0.8), yt - tw, yt + 1))
    P = [thru(1), thru(-1)]                                         # posts between the cells: the lugs alone let the middle of the pack swing out in a hard landing (calc_modules.py)
    c = c.cut(*[cyl(7.2, (x, yt - 4, z), (x, yt + 1, z)) for x, z in P])
    n = pxz(4.0, LEAD_OUT[1] + 90)                                  # grommets of the leads in the end wall
    c = c.cut(*[cyl(3.3, (q[-1][0] - 2 * n[0], q[-1][1], q[-1][2] - 2 * n[1]), (q[-1][0] + n[0], q[-1][1], q[-1][2] + n[1])) for q, _ in lead_paths()])
    k.both("pack_frame", solid(c.clean()), "LR", render="nylon", rho="pa12")
    k.both("pack_window", solid(prism(ol(1.0), yt - tw, yt).cut(*[cyl(7.2, (x, yt - 4, z), (x, yt + 1, z)) for x, z in P])), "LR", render="polycarb", rho="pc")
    k.link2("pack_window_{s}", "pack_frame_{s}", "bonded", "LR")
    k.both("holder_in", holder(Y_CELL - 1, -1), "LR", key="holder", render="orange", rho="pc")
    k.both("holder_out", holder(Y_CELL + CELL["h"] - 4, 1), "LR", key="holder", render="orange", rho="pc")
    k.both("cells", compound(cells()), "LR", render="battery", mass=39 * CELL["m"] * .98, kind="cots")
    k.both("cell_ends", compound(cells(16.0, 0, CELL["h"] - .3) + cells(16.0, CELL["h"] - .3, 0)), "LR", render="alu", mass=39 * CELL["m"] * .02, kind="cots", part_of="cells", pn="on the cells", price=0.001, verified=True)
    k.link2("cell_ends_{s}", "cells_{s}", "one piece", "LR")
    k.both("strips_in", strips(True, Y_CELL - .5), "LR", key="strips", render="brass", rho="brass")
    k.both("strips_out", strips(False, Y_CELL + CELL["h"]), "LR", key="strips", render="brass", rho="brass")
    k.both("bms", box(-61.5, 61.5, 70, 135, *Z_BMS), "LR", render="alu", mass=0.19, kind="cots")
    k.both("pack_fuse", box(62.6, 74.4, 75, 116, -144, -136.2), "LR", render="polycarb", mass=0.012, kind="cots")
    for a, b, how in (("holder_in", "cells", BOND), ("holder_out", "cells", BOND), ("strips_in", "cell_ends", "spot welded"), ("strips_out", "cell_ends", "spot welded"),
                      ("holder_in", "pack_frame", "gap filled with 2K polyurethane"), ("holder_out", "pack_frame", "gap filled with 2K polyurethane"), ("bms", "pack_frame", "bonded with thermal silicone"), ("pack_fuse", "pack_frame", "bolted to the leads, held in a clip"), ("strips_in", "holder_in", "on it"), ("strips_out", "holder_out", "on it"),
                      ("cells", "pack_insulation", "gap filled with neutral silicone"), ("strips_in", "pack_insulation", "gap filled with neutral silicone")):
        k.link2(a + "_{s}", b + "_{s}", how, "LR")
    for n in ("pack_frame", "pack_floor"):
        k.link2("pack_bond_{s}", n + "_{s}", "primed and bonded per BATTERY.md", "LR")
    for i, (sg, j) in enumerate([(sg, j) for sg in (1, -1) for j in (0, 1)]):
        x, z = lug(sg, *LUG[j][:2])
        k.screw2(f"pack_m4_{{s}}{i}", 4, (x, y0 + H_LUG, z), (0, -1, 0), ["pack_floor_{s}", "plate_{s}"], tags="LR", tool_len=130, step="B6 packs", **PACK_M4)
    a, b = yt - 5.3, yt - 2.2                                       # shoulder of the liner under the screw's cone; its flange lies on the outer holder
    for i, (x, z) in enumerate(P):
        q = lambda r, u, v, r0=None: cyl(r, (x, u, z), (x, v, z)) if r0 is None else tube(r0, r, (x, u, z), (x, v, z))
        k.both(f"pack_post{i}", solid(q(3.5, y0, a - .2).fuse(q(6.0, y0, y0 + T_POST), q(3.0, y0 - 4.6, y0)).cut(cyl(1.25, (x - 9, 110, z), (x + 9, 110, z))).clean()), "LR", key="pack_post", rho="al7075")
        k.both(f"pack_liner{i}", solid(q(4.5, y0 + T_POST, b).fuse(q(7.0, b, yt)).cut(q(3.6, y0, a)).clean()), "LR", key="pack_liner", render="nylon_light", rho="peek")
        k.both(f"pack_ring{i}", q(6.0, y0 + T_POST, y0 + T_POST + .4, 4.6), "LR", key="pack_ring", render="nylon_light", rho="peek")
        k.link2(f"pack_ring{i}_{{s}}", f"pack_post{i}_{{s}}", "lies loose on its foot, comes out with the pack", "LR")
        k.both(f"post_insert{i}", post_insert((1, -1)[i]), "LR", key="post_insert", render="steel", rho="steel")
        k.link2(f"post_insert{i}_{{s}}", "plate_{s}", "pressed in from inside with retaining compound", "LR")
        k.link2(f"pack_post{i}_{{s}}", f"post_insert{i}_{{s}}", "M6 thread with thread lock", "LR")
        k.link2(f"pack_liner{i}_{{s}}", "pack_window_{s}", "bonded", "LR")
        k.link2(f"pack_liner{i}_{{s}}", "holder_in_{s}", "slides through", "LR")
        k.link2(f"pack_liner{i}_{{s}}", "holder_out_{s}", "its flange lies on it", "LR")
        k.screw2(f"pack_top_{{s}}{i}", 4, (x, yt, z), (0, -1, 0), [f"pack_liner{i}_{{s}}", f"pack_post{i}_{{s}}"], tags="LR", head="FHCS", L=12, T=.8, tool_len=60, step="B6 packs")


# ------------------------------------------------------------------------------------------------ ring around the hub: power electronics and computer
# Same grid in both bowls, 4 mm between the sectors: contactor or regen clamp at the bottom, two terminal trays, computer (left) or converters (right) on top,
# where the plate takes their heat. Beside the pack: a shoulder with relays or the 12 V side in front, the battery connector behind. Wires in three planes on
# arcs around the axle: minus Y_M, looms Y_K, plus Y_P; they leave the terminals in one plane, side by side. Everything here in left coordinates.
BOT, TOP, A_T = (-135.0, -45.0), (43.5, 136.5), 20.0                  # sectors; middle of the front terminal tray (rear: 180 - A_T)
TRM = (-3.5, 43.5)                     # its sector
SHO = (-34.7, -34.7 + 4 * PITCH)       # shoulder in front of the pack
TF = YO + 2.0                          # floor of the trays
Y_M, Y_K, Y_P = 72.05, 79.5, 87.0
Y_T = 79.5                             # wires at the mouths of all terminals
R0_, R_BOT, BT = 70.0, 117.0, 4.5      # inner and outer radius of the ring; floor of the bottom tray
R_W, WT = 98.0, 23.05                  # terminal block: inner end, middle across
R_MOUTH = R_W + 21.1
R_ARC = (134.0, 130.0)                 # radius of the 48 V wires beside the terminals and at the bottom
A_RES, R_RES = -14.4, 80.5             # wirewound resistor between the harness and the terminals
STOP_LOW = (154.0, -56.0)              # M8 head of the front arm's lower stop on the plate, y to 69.4
SHO_R, SHO_SCREWS = (174.0, 219.5), ((141.5, -86.7), (218.8, -56.6))
GUARD_Y = (103.0, 105.0)
POSTS = ((48.0, -57.5), (60.5, -93.1))
R_TIL = 1.3                            # walls and floor of the computer's housing
RC1, Y_LID = 198.0, 117.5              # outer radius of the housing, top of its walls (cover to y 120: M3 x 60 reaches through the plate)
Z_J = 74.5                              # inner edge of the computer's board
Y_CAR = 92.0                           # carrier over the computer

SPEC.update({
    "contactor": dict(pn="Albright SW60B, 12 V coil, 96 V blowouts", supplier="Albright dealers", price=58.0, verified=True, source="Albright SW60 data sheet: 81 x 37 x 33, 0.198 kg, 80 A thermal, M6 studs, M4 side holes 17 and 29.7 from the base, 5.75 deep"),
    "wago": dict(pn="WAGO 221-615", supplier="Farnell / RS 1750358", price=1.6, verified=True, url="https://www.farnell.com/datasheets/2617045.pdf", source="WAGO data sheet: 36.7 x 10.1 x 21.1, 7.1 g, 0.5-6 mm2, 41 A"),
    "relay": dict(pn="Pololu 2482 relay carrier 12 V SPDT", supplier="Pololu", price=7.95, verified=True, url="https://www.pololu.com/product/2482", source="vendor page: 25.4 x 30.5 x 22.9, 16 g"),
    "rc_relay": dict(pn="Pololu 2804 RC switch with relay", supplier="Pololu", price=19.95, verified=True, url="https://www.pololu.com/product/2804", source="vendor page: 25.4 x 34.3 x 22.9, 17 g"),
    "rc_rx": dict(pn="RadioMaster ER4 ELRS PWM receiver", supplier="RadioMaster", price=14.99, verified=True, source="vendor page: 30 x 15 x 5, 3 g; fail-safe 'no pulses' to be set and tested"),
    "bus_cap": dict(pn="Nichicon LGW 2200 uF 80 V snap-in 22 x 40", supplier="Mouser", price=4.5, verified=False, source="usual size of the class"),
    "precharge": dict(pn="Arcol HS50 47R J", supplier="RS 1623499", price=5.5, verified=True, source="RS: 49.1 long, 14.8 high, 28 over the flange; hole pattern 39.7 x 21.4 from memory, to be measured"),
    "brake_res": dict(pn="Arcol HS50 2R2 J", supplier="RS", price=5.5, verified=True, source="as HS50 47R"),
    "clamp": dict(pn="ODrive Regen Clamp", supplier="ODrive Robotics PWR-CLMP1", price=89.0, verified=True, url="https://docs.odriverobotics.com/v/latest/hardware/regen-clamp-datasheet.html", source="data sheet: 66 x 50 x 15.3, 28 g, 10-58 V, 80 A peak brake current"),
    "dcdc12": dict(pn="Pololu 5677 D42V110F12 (12 V 9 A, input to 60 V)", supplier="Pololu", price=69.95, verified=True, url="https://www.pololu.com/product/5677", source="vendor page: 31.8 x 43.2 x 11.4, 15 g"),
    "dcdc24": dict(pn="Pololu 5579 D42V55F24 (24 V 4 A, input to 60 V)", supplier="Pololu", price=47.95, verified=True, url="https://www.pololu.com/product/5579", source="vendor page; 25.4 x 25.4 x 9 as its 12 V sister"),
    "reg5": dict(pn="Pololu 2850 D24V25F5 (5 V 2.5 A)", supplier="Pololu", price=25.95, verified=True, url="https://www.pololu.com/product/2850", source="vendor page: 17.8 x 17.8 x 8.8, 2.6 g"),
    "servo_if": dict(pn="Waveshare Bus Servo Adapter (A)", supplier="Waveshare", price=5.0, verified=False, source="size 42 x 33 assumed"),
    "amp": dict(pn="Adafruit 3006 MAX98357A I2S amplifier 3 W", supplier="Adafruit", price=5.95, verified=False, source="19.4 x 17.8 x 3 from memory of the product page"),
    "led_drv": dict(pn="Adafruit 5648 MOSFET driver", supplier="Adafruit", price=3.95, verified=False, source="25.4 x 17.8 from memory of the product page"),
    "ptc_12v": dict(material="FR4 1.6 mm, 5 resettable fuses (2, 2, 3, 3, 5 A), 7 screw terminals", process="own board, 2 layers, assembled", finish="conformal coating", price=22.0),
    "dc_fuse": dict(pn="Littelfuse FHAC0002 inline ATO holder with 58 V fuse (15 A converters, 10 A console)", supplier="Mouser", price=5.0, verified=False, source="size assumed"),
    "tray": dict(PRINT, price=7.0, qty_note="snap pockets; the boards get a conformal coating"),
    "guard": dict(material="clear polycarbonate sheet 2 mm, UL94 V-0", process="routed", finish="none", price=5.0, qty_note="over the live 48 V studs and terminals"),
    "comb": dict(PRINT, price=1.0, qty_note="wires snap in from outside"),
    "wire": dict(material="silicone wire, gauge as in wiring.py", process="cut, crimp", finish="orange: 48 V", price=1.5),
    "loom": dict(material="wires as in wiring.py, braided PET sleeve", process="made on a board", finish="black", price=9.0),
    # computer
    "j401": dict(pn="Seeed 102110769 reComputer J401 carrier with 256 GB NVMe and M.2 WiFi card", supplier="Seeed Studio", price=179.0, verified=True, source="vendor drawing: 100 x 80, ports on one 100 mm edge; hole positions scaled from a photo, measure before printing the housing"),
    "orin_nx": dict(pn="NVIDIA Jetson Orin NX 16 GB (900-13767-0000-000)", supplier="Seeed / Arrow", price=699.0, verified=True, source="NVIDIA: 69.6 x 45 mm SO-DIMM; price of autumn 2025 dealers"),
    "heat_block": dict(material="6061-T6 45 x 40 x 8.5", process="saw, face", finish="none, sealed into the housing with silicone, thermal film to the plate, effective impedance incl contacts at most 0.24 K cm2/W under preload, ASTM D5470", price=6.0),
    "can_if": dict(pn="InnoMaker USB2CAN (gs_usb, 1 Mbit/s)", supplier="InnoMaker", price=29.0, verified=True, source="vendor drawing: 50 x 31 board; height 14 from another listing"),
    "router": dict(pn="Teltonika RUT241 (LTE, WiFi, 2 x Ethernet, 9-30 V)", supplier="Teltonika dealers", price=170.0, verified=True, source="Teltonika flyer 2025: 83 x 25 x 74 mm, 130 g, 9-30 V DC; dealer price"),
    "comp_tray": dict(PRINT, price=34.0, qty_note="floor, walls and posts in one piece, smoothed, inlet facing the core"),
    "comp_cover": dict(material="clear polycarbonate sheet 1.5 mm, UL94 V-0", process="routed, outlet and fan holes", finish="none", price=9.0),
    "comp_gasket": dict(material="silicone sponge cord 2.4 mm, pressed to 1 mm", process="cut, glued to a ring in the groove", price=3.0),
    "carrier": dict(PRINT, price=9.0),
    "comp_fan": dict(pn="Noctua NF-A4x10 5V PWM, 40 x 40 x 11, without corner pads", supplier="Noctua", price=17.0, verified=True,
                     source="Manufacturer, 32 mm hole spacing and 11 mm overall without pads. Check hole clearance and wiring on receipt.",
                     url="https://www.noctua.at/en/products/nf-a4x10-5v-pwm/specifications"),
    "nx_pad": dict(pn="soft insulating gap filler, 40 x 40 mm, compressed 0.50 mm", supplier="by performance specification", price=8.0, material="dielectric gap pad", verified=False,
                   source="Require total impedance at both contacts ≤ 0.80 K cm²/W installed (D5470). Confirm stack height and compression load with the module vendor."),
    "plugs": dict(pn="angled plugs: 3 x USB-A 3.0, USB-C, 2 x RJ45, 5.5 x 2.5", supplier="cable dealers", price=24.0, verified=False, source="usual sizes"),
    "data_lead": dict(pn="ready-made cables: USB 3 (4.5 mm), Ethernet 100 Mbit/s flat pairs, USB-C", supplier="cable dealers", price=8.0, verified=False, source="usual diameters"),
})


def tile2(r0, r1, a0, a1, o=2.0, c=4.0):
    """Outline: sector of a ring, its radial sides parallel to the neighbour's and 2 x o apart, corners c."""
    n = max(8, int((a1 - a0) / 2.5))
    return shapely.Polygon(arc(r1 + o, a0, a1, n) + arc(r0 - o, a1, a0, n)).buffer(-o - c, quad_segs=6).buffer(c, quad_segs=6).simplify(.01)


def flat(g, y0, y1):
    """Outline (x, z) to a sheet y0 ... y1."""
    s = extrude_xz(list(g.exterior.coords)[:-1], y0, y1)
    return s.cut(*[extrude_xz(list(h.coords)[:-1], y0 - 1, y1 + 1) for h in g.interiors]) if g.interiors else s


def tile(r0, r1, a0, a1, y0, y1, o=2.0, c=4.0):
    return flat(tile2(r0, r1, a0, a1, o, c), y0, y1)


def blk(a, r, t, wr, wt, y0, y1, g=0.0):
    """Box in the frame of a tray: a its middle angle; r from ... to, t = middle across (to the left when looking outward)."""
    return rot_y(box(r - g, r + wr + g, y0, y1, t - wt / 2 - g, t + wt / 2 + g), -a)


def rt(a, r, t=0.0):
    """x, z of the point r, t in the frame of the angle a."""
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return r * c - t * s, r * s + t * c


# what stands on a board: look, middle across t, middle along r (from the board's edge), width t, width r (0: round), height above the board
DET = {
    "relay": [("motor_black", 0, 10.6, 15.6, 19.2, 19.5), ("nylon", 0, 25.6, 15.2, 7.8, 10), ("alu", -5, 25.6, 3.6, 0, 10.4), ("alu", 0, 25.6, 3.6, 0, 10.4), ("alu", 5, 25.6, 3.6, 0, 10.4)],
    "rc_relay": [("motor_black", 0, 10.6, 15.6, 19.2, 19.5), ("nylon", 0, 29.6, 15.2, 7.8, 10), ("alu", -5, 29.6, 3.6, 0, 10.4), ("alu", 0, 29.6, 3.6, 0, 10.4), ("alu", 5, 29.6, 3.6, 0, 10.4)],
    "clamp": [("alu", -20, 13, 16, 0, 13.7), ("alu", -20, 31, 16, 0, 13.7), ("motor_black", 2, 12, 16, 15, 5), ("motor_black", 2, 32, 16, 15, 5), ("motor_black", 20, 38, 12, 12, 7)],
    "dcdc12": [("motor_black", -6, 14, 14, 13, 8.4), ("motor_black", 9, 14, 9, 9, 4), ("alu", -14, 5, 6, 0, 9.4), ("alu", -14, 26, 6, 0, 9.4), ("alu", 14, 26, 6, 0, 9.4), ("nylon", 17, 14, 7, 12, 9)],
    "dcdc24": [("motor_black", -4, 9, 11, 10, 6.9), ("alu", 7, 7, 5, 0, 6.9), ("alu", 7, 14, 5, 0, 6.9), ("nylon", 0, 21.5, 20, 5, 6)],
    "reg5": [("motor_black", 0, 7, 8, 8, 6.8), ("nylon", 0, 15.5, 13, 3, 6)],
    "servo_if": [("nylon", -14, 7, 9, 13, 11), ("motor_black", 4, 14, 7, 7, 1.6), ("nylon", 12, 27, 14, 7, 7), ("alu", -12, 26, 9, 8, 4)],
    "amp": [("motor_black", 0, 7, 4, 4, 1.2), ("nylon", 0, 14.6, 8, 5, 9)],
    "led_drv": [("motor_black", 0, 9, 7, 7, 3), ("nylon", 0, 20.5, 12, 7, 9), ("alu", -2.6, 20.5, 3.4, 0, 9.4), ("alu", 2.6, 20.5, 3.4, 0, 9.4)],
    "ptc_12v": [("nylon", 0, 20.6, 38, 7.8, 10), *[("orange", -16 + 8 * q, 7, 6.5, 3.2, 9) for q in range(5)], *[("alu", -15 + 5 * q, 20.6, 3.4, 0, 10.4) for q in range(7)]],
    "can_if": [("alu", 0, 42.5, 12.2, 16, 11), ("nylon", 0, 6, 15.5, 9, 9), ("motor_black", -4, 20, 7, 7, 1.6), ("motor_black", 5, 22, 5, 5, 1.6)],
}
# boards: name, kind, angle, r, t, size along r, size across, y of the underside, kg, turned
SHOW = [-19.95 + q for q in (-9.45, 0.0, 9.45)]
SHO_ITEMS = {
    "L": [("relay_pre", "relay", SHOW[0], 181.0, 0.0, 30.5, 25.4, TF + 2, .016, 0), ("relay_coil", "relay", SHOW[1], 181.0, 0.0, 30.5, 25.4, TF + 2, .016, 0), ("rc_relay", "rc_relay", SHOW[2], 181.0, 0.0, 34.3, 25.4, TF + 2, .017, 0)],
    "R": [("ptc_12v", "ptc_12v", -25.9, 184.0, 0.0, 25.0, 42.0, TF + 2, .012, 0), ("led_drv0", "led_drv", -15.0, 184.0, 0.0, 25.4, 17.8, TF + 2, .003, 0), ("led_drv1", "led_drv", -8.9, 184.0, 0.0, 25.4, 17.8, TF + 2, .003, 0)],
}
A_DC = (59.5, 91.1, 121.6)              # converters and fuses: equal gaps in the sector
TOP_ITEMS = [("dcdc24", "dcdc24", A_DC[0], 77.0, 0.0, 25.4, 25.4, YO + 1, .009, 0), ("dcdc12", "dcdc12", A_DC[1], 77.0, 0.0, 31.8, 43.2, YO + 1, .015, 0)]
TOP_SCREWS = ((100.0, 72.2), (100.0, 110.1), (77.0, 47.2), (77.0, 132.8))
A_WING = (57.0, 123.0)
R_CAN = 104.0                          # the adapters: terminals toward the hub, USB toward the gap in front of the outer boards
CAR_ITEMS = [("can_if0", "can_if", A_WING[0], R_CAN, 0.0, 50.8, 31.6, Y_CAR + 3.6, .014, 0), ("can_if1", "can_if", A_WING[1], R_CAN, 0.0, 50.8, 31.6, Y_CAR + 3.6, .014, 0),
             ("reg5", "reg5", 53.2, 170.5, 0.0, 17.8, 17.8, Y_CAR + 3.6, .003, 0), ("amp", "amp", 61.4, 170.5, 0.0, 17.8, 19.4, Y_CAR + 3.6, .003, 0), ("coil_drv", "led_drv", 130.6, 158.0, 0.0, 25.4, 17.8, Y_CAR + 3.6, .003, 0)]
FAN = (120.0, 168.0)                     # exhaust on the outside of the cover, facing the wheel cavity
INTAKE = (58.0, 168.0)                   # from the open centre, beyond the heat spreader
AIR_IN, AIR_OUT = 20.0, 18.5             # radii in mm
NX_HALF, BLOCK_T = 22.5, 8.5              # half-width and thickness of the machined heat spreader
WP = dict(minus=-WT, plus=WT)           # the two terminal blocks of a tray: middle across; in the rear tray plus is the lower one, too


def pocket(a, r, t, wr, wt, y0, y1, f=TF):
    """Corner walls 1.4 mm around a board, and four feet under it; f the floor it stands on."""
    w = blk(a, r, t, wr, wt, f - .5, y1, 1.6).cut(blk(a, r, t, wr, wt, y0, y1 + 1, .2), blk(a, r + 3, t, wr - 6, wt - 6, f - 1, y1 + 1))
    d = min(wr, wt) * .5
    b = y0 - 9 if y0 < f + 1 else f
    return w.cut(blk(a, r - 5, t, wr + 10, wt - d, b, y1 + 1), blk(a, r + d / 2, t, wr - d, wt + 10, b, y1 + 1))


def terminal_tray(cap):
    """Two blocks on one line, their mouths in one plane, the two screws on the middle radius between them; with cap the bus capacitor lies in front of them."""
    a = A_T
    g = tile2(R0_ if cap else R_W - 2.5, 150.0, *TRM)
    lim = shapely.Polygon([rt(a, r, t) for r, t in ((0, -99), (R_MOUTH - .5, -99), (R_MOUTH - .5, 99), (0, 99))])
    s = flat(g.intersection(lim).buffer(-2).buffer(2), YO, TF)
    u, add = Y_T - 5.05, []
    for t in WP.values():
        add.append(blk(a, R_W, t, 21.1, 36.7, TF - .5, u).cut(blk(a, R_W + 2, t, 17.1, 32.7, TF - 1, u + 1)))
        add.append(blk(a, R_W, t, 21.1, 36.7, TF - .5, u + 4, 1.4).cut(blk(a, R_W, t, 21.1, 36.7, TF - 1, u + 5, .2), blk(a, R_W - 5, t, 20, 28, TF, u + 5), blk(a, R_W + 11, t, 20, 34.8, TF - 1, u + 5)))
    if cap:
        add.append(blk(a, 74, 0, 20, 34, TF - .5, 82, 0).cut(rot_y(cyl(11.1, (84, Y_CAP, -30), (84, Y_CAP, 30)), -a), blk(a, 70, 0, 30, 18, TF, 90)))
    add += [cyl(4.2, (x, TF - .5, z), (x, TF + 1, z)) for x, z in [rt(a, r) for r in T_SCREWS]]
    s = s.fuse(*add)
    return solid(max(s.clean().Solids(), key=lambda q: q.Volume()))


T_SCREWS, Y_CAP = (110.0, 122.0), 81.6         # not nearer to the axle: there the arm's load bends the plate most, a hole triples it


def bottom_tray(side):
    s = tile(R0_, R_BOT, *BOT, YO, YO + BT)
    for m in (1, -1):
        for x, z in POSTS:
            s = s.fuse(cyl(4.2, (m * x, YO, z), (m * x, GUARD_Y[0], z)))
    if side == "L":
        s = s.fuse(box(-44, 26, YO + 3, YO + 10, -114, -73)).cut(box(-40.8, 22.8, YO + BT, 90, -112.3, -74.7), box(-32, 14, YO + BT, 90, -120, -60))
    else:
        s = s.cut(box(-33.5, 33.5, YO - 1, 90, -R_C - 50.5, -R_C + .5))
    return solid(s.clean())


R_C = 65.5                          # inner edge of the clamp's board


def shoulder(side):
    """Tray in front of the pack, in the band of the cells: relays or 12 V side; a lug at both ends for the screws, where the plate has metal."""
    g = tile2(*SHO_R, *SHO)
    (x0, z0), (x1, z1) = SHO_SCREWS
    c0, c1 = shapely.Point(x0, z0).buffer(5.0), shapely.Point(x1, z1).buffer(5.0)
    near = lambda a, r: shapely.Point(pxz(r, a)).buffer(5.0)
    g = shapely.unary_union([g, shapely.unary_union([c0, near(SHO[0] + 4.0, SHO_R[0] + 8)]).convex_hull, shapely.unary_union([c1, near(SHO[1] - 4.0, SHO_R[1] - 9), near(SHO[1] - 9.0, SHO_R[1] - 6)]).convex_hull]).buffer(1.5).buffer(-1.5)
    s = flat(g, YO, TF).fuse(*[cyl(4.2, (x, YO, z), (x, TF + 1, z)) for x, z in SHO_SCREWS])
    s = s.fuse(*[pocket(a, r, t, wr, wt, y0, y0 + 4.0) for n, kind, a, r, t, wr, wt, y0, *_ in SHO_ITEMS[side]])
    return solid(s.cut(cyl(8.6, (STOP_LOW[0], YO - 1, STOP_LOW[1]), (STOP_LOW[0], 90, STOP_LOW[1]))).clean())


def top_tray():
    """Converters on the plate through windows, two fuse holders."""
    s = tile(R0_, R_BOT, *TOP, YO, TF)
    s = s.fuse(*[pocket(a, r, t, wr, wt, y0, y0 + 4.0) for n, kind, a, r, t, wr, wt, y0, *_ in TOP_ITEMS],
               *[blk(A_DC[2], 76, t, 36, 9, TF - .5, TF + 5, 1.4).cut(blk(A_DC[2], 76, t, 36, 9, TF, TF + 6, .2), blk(A_DC[2], 82, t, 24, 20, TF, TF + 6)) for t in FUSES],
               *[cyl(4.2, (x, YO, z), (x, TF + 1, z)) for x, z in [pxz(*q) for q in TOP_SCREWS]])
    s = s.cut(*[cyl(3.2, (x, TF + 1, z), (x, TF + 9, z)) for x, z in [pxz(*q) for q in TOP_SCREWS]])
    return solid(s.cut(*[blk(a, r, t, wr, wt, YO - 1, TF + 1, .5) for n, kind, a, r, t, wr, wt, *_ in TOP_ITEMS]).clean())


FUSES = (-5.8, 5.8)


def mirror_yz(s):
    return s.mirror("YZ")


def fixing(k, n, tr, x, z, y0, side, L, step):
    """M3 through a tray into the plate."""
    f = (lambda x, z: (x, z)) if side == "L" else (lambda x, z: (-x, z))
    u, y = f(x, z), 1 if side == "L" else -1
    k.screw(n, 3, (u[0], y * y0, u[1]), (0, -y, 0), [*tr, f"plate_{side}"], head="BHCS", L=L, tool_len=120, step=step)


def unit_(k, f, it, tr):
    """One bought board on its tray: printed circuit, black parts, metal parts."""
    n, kind, a, r, t, wr, wt, y0, m, turn = it
    k.add(n, f(blk(a, r, t, wr, wt, y0, y0 + 1.6)), key=kind, render="pcb", mass=m * .4, kind="custom" if kind == "ptc_12v" else "cots")
    k.link(n, tr, "snap pocket")
    look = {}
    for c, tc, rc, dt, dr, h in DET[kind]:
        if turn:                                                    # board lying across: its long side along t
            tc, rc, dt, dr = rc - wt / 2, tc + wr / 2, dr or dt, dt if dr else 0
        y = y0 + 1.6
        look.setdefault(c, []).append(blk(a, r + rc - dr / 2, t + tc, dr, dt, y, y + h) if dr else rot_y(cyl(dt / 2, (r + rc, y, t + tc), (r + rc, y + h, t + tc)), -a))
    for i, (c, s) in enumerate(look.items()):
        k.add(f"{n}_p{i}", f(compound(s)), render=c, mass=m * .6 / len(look), kind="cots", part_of=n, pn=f"on {n}", price=0.001, verified=True)
        k.link(f"{n}_p{i}", n, "soldered")
        for q in range(i):
            k.link(f"{n}_p{i}", f"{n}_p{q}", "on the same board")


def wago(k, f, a, side, tag):
    y = Y_T - 5.05
    for pol, t in WP.items():
        n = f"wago_{pol}_{tag}{side}"
        b = blk(a, R_W, t, 21.1, 36.7, y, y + 8.6)
        lev = compound([blk(a, R_W + 2, t + 7.1 * (q - 2), 15.5, 5.9, y + 8.6, y + 10.1) for q in range(5)])
        k.add(n, f(b), key="wago", render="nylon_light", mass=.0055, kind="cots")
        k.add(n + "_levers", f(lev), render="orange", mass=.0016, kind="cots", part_of=n, pn="on the terminal block", price=0.001, verified=True)
        k.link(n + "_levers", n, "hinged")
        k.link(n, f"tray_{tag}_{side}", "snap pocket")


def resistor(a, r):
    """Arcol HS50 lying along the radius: flange, ribbed body, wires' ends."""
    s = blk(a, r, 0, 49.1, 28.0, YO, YO + 2.5).fuse(blk(a, r + 4, 0, 41.1, 15.0, YO + 2, YO + 14.8))
    return solid(s.cut(*[blk(a, r + 3, t, 44, 1.2, YO + 10.5, YO + 16) for t in (-5, -2.5, 0, 2.5, 5)]).clean())


def dial(k):
    for side, f in (("L", lambda q: q), ("R", c2)):
        # bottom: contactor or regen clamp, live terminals under a clear cover
        n = f"tray_main_{side}"
        k.add(n, f(bottom_tray(side)), key="tray", render="nylon", rho="pa12")
        k.add(f"guard_{side}", f(tile(R0_, R_BOT, *BOT, *GUARD_Y)), key="guard", render="polycarb", rho="pc")
        for i, (m, (x, z)) in enumerate([(m, q) for m in (1, -1) for q in POSTS]):
            fixing(k, f"guard_screw_{side}{i}", [f"guard_{side}", n], m * x, z, GUARD_Y[1], side, 45, "B7 dial")
        # terminals: motor bus in front, battery bus behind
        for key, a, m in (("eye", A_T, 1), ("eyeR", 180 - A_T, -1)):
            n = f"tray_{key}_{side}"
            s = terminal_tray(side == "R" and m > 0)
            k.add(n, f(s if m > 0 else mirror_yz(s)), key="tray", render="nylon", rho="pa12")
            for i, r in enumerate(T_SCREWS):
                x, z = rt(A_T, r)
                fixing(k, f"tray_screw_{key}_{side}{i}", [n], m * x, z, TF + 1, side, 8, "B7 dial")
            wago(k, f, a, side, key)
        n = f"tray_shoulder_{side}"
        k.add(n, f(shoulder(side)), key="tray", render="nylon", rho="pa12")
        for it in SHO_ITEMS[side]:
            unit_(k, f, it, n)
        for i, (x, z) in enumerate(SHO_SCREWS):
            fixing(k, f"shoulder_screw_{side}{i}", [n], x, z, TF + 1, side, 8, "B7 dial")
        n = f"cradle_{side}"
        k.add(n, f(cradle()), key="tray", render="nylon", rho="pa12")
        for i, (r, t) in enumerate(CRADLE_SCREWS):
            x, z = rt(A_T, r, t)
            fixing(k, f"cradle_screw_{side}{i}", [n], -x, z, TF + 1, side, 8, "B7 dial")
        n = "precharge" if side == "L" else "brake_res"
        k.add(n, f(resistor(A_RES, R_RES)), render="alu", mass=.045, kind="cots")
        for i, m in enumerate((1, -1)):
            fixing(k, f"{n}_screw{i}", [n], *rt(A_RES, R_RES + 24.55 + m * 19.85, m * 10.7), YO + 2.5, side, 8, "B7 dial")
    # contactor: screwed to its tray from below, on the bench
    k.add("contactor", box(-40.5, 22.5, YO + BT, YO + BT + 33, -112.0, -75.0), render="motor_black", mass=.178, kind="cots")
    st = [cyl(3.0, (22.5, Y_ST, z), (40.5, Y_ST, z)).fuse(cyl(5.8, (24.0, Y_ST, z), (29.0, Y_ST, z)), cyl(6.0, (22.5, Y_ST, z), (24.0, Y_ST, z))) for z in STUD]
    k.add("contactor_studs", compound(st), render="brass", mass=.02, kind="cots", part_of="contactor", pn="on the contactor", price=0.001, verified=True)
    k.link("contactor_studs", "contactor", "one piece")
    for i, d in enumerate((17.0, 29.7)):
        k.screw(f"contactor_screw{i}", 4, (-40.5 + d, YO, -93.5), (0, 1, 0), ["tray_main_L", "contactor"], head="FHCS", max_engage=5.75, L=8, step="B0 contactor on its tray, on the bench")
    unit_(k, c2, ("clamp", "clamp", -90.0, R_C, 0.0, 50.0, 66.0, YO + 1, .028, 0), "tray_main_R")
    k.add("clamp_pad", c2(blk(-90.0, R_C, 0, 50, 66, YO, YO + 1)), key="pad", render="nylon_light", mass=50 * 66 * 2.5e-6, kind="consumable")
    k.add("bus_cap", c2(rot_y(cyl(11.0, (84, Y_CAP, -20.5), (84, Y_CAP, 20.5)), -A_T)), render="motor_black", mass=.022, kind="cots")
    k.link("bus_cap", "tray_eye_R", "snap cradle")
    k.add("rc_rx", blk(SHOW[2], 183.0, 0, 15.0, 20.0, TF + 2 + 1.6 + 19.5 + .5, TF + 2 + 1.6 + 24.5), render="pcb", mass=0.003, kind="cots")
    k.link("rc_rx", "rc_relay_p0", "foam tape")
    # converters: on the right plate
    k.add("tray_top_R", c2(top_tray()), key="tray", render="nylon", rho="pa12")
    for i, q in enumerate(TOP_SCREWS):
        fixing(k, f"top_screw{i}", ["tray_top_R"], *pxz(*q), TF + 1, "R", 8, "B7 dial")
    for it in TOP_ITEMS:
        unit_(k, c2, it, "tray_top_R")
        n, _, a, r, t, wr, wt = it[:7]
        k.add(f"{n}_pad", c2(blk(a, r, t, wr, wt, YO, YO + 1)), key="pad", render="nylon_light", mass=wr * wt * 2.5e-6, kind="consumable")
    for i, t in enumerate(FUSES):
        a = A_DC[2]
        k.add(f"dc_fuse{i}", c2(solid(blk(a, 79, t, 30, 9, TF, TF + 14).fuse(blk(a, 76, t, 36, 7, TF, TF + 10)).clean())), key="dc_fuse", render="nylon", mass=.012, kind="cots")
        k.add(f"dc_fuse{i}_blade", c2(blk(a, 84.5, t, 19, 5, TF + 14, TF + 20)), render="orange", mass=.003, kind="cots", part_of=f"dc_fuse{i}", pn="in the holder", price=0.001, verified=True)
        k.link(f"dc_fuse{i}", "tray_top_R", "snap pocket")
        k.link(f"dc_fuse{i}_blade", f"dc_fuse{i}", "plugged")
    computer(k)
    wires(k)


# ---- computer: one ventilated housing on top of the left bowl. Module down on the plate through a block of aluminium, above the board a carrier with the router and the adapters
J_HOLES = ((46.3, 3.8), (-46.3, 3.8), (46.3, 62.4), (-46.3, 62.4))
CAR_POSTS = ((57.5, 91.0), (-57.5, 91.0), (57.5, 140.0), (-57.5, 140.0))
LID_POSTS = ((75.8, 48.6), (75.8, 131.4), (124.0, 46.6), (124.0, 133.4), (192.0, 47.4), (192.0, 90.0), (192.0, 132.6))      # r, deg
C_LUGS = ((137.6, 150.4), (0.0, 204.0), (-137.6, 150.4))               # lugs of the housing on the three spokes of the plate; inside, the first two lid screws go through into the plate
Y_J = YO + 18.0                        # underside of the board
R_ANT, Y_ANT = 112.0, 112.0             # where the antennas' leads leave the housing: over the terminals
OD10, ODK = 5.5, 8.5                   # 10 AWG silicone; loom
R_LOOM = 148.0


PLUG = (20.0, 12.0)                    # window for a loom: its USB-A plug (16 x 8.5 with the moulding) and the RJ45 pass


def gland(a, r, y, d, sg, plugs):
    """Opening through the radial wall of the housing at the angle a (sg: the inside is on the side of growing t), and the slit TPU grommet in it.
    A loom has a window that its plugs pass one by one; the antennas' lead lies above the carrier and lifts out of a slot, plugs and all."""
    def c(q, t0, t1, cut=False):                                       # the opening's outline, q wider all round
        if plugs:
            w, h = PLUG[0] / 2 - PLUG[1] / 2, PLUG[1] / 2 + q
            return rot_y(cyl(h, (r - w, y, sg * t0), (r - w, y, sg * t1)).fuse(cyl(h, (r + w, y, sg * t0), (r + w, y, sg * t1)), box(r - w, r + w, y - h, y + h, *sorted((sg * t0, sg * t1)))), -a)
        h = d / 2 + 1.1 + q
        return rot_y(cyl(h, (r, y, sg * t0), (r, y, sg * t1)).fuse(box(r - h, r + h, y, Y_LID + cut, *sorted((sg * t0, sg * t1)))), -a)
    lead = rot_y(cyl(d / 2 + .1, (r, y, -9 * sg), (r, y, 9 * sg)), -a)
    g = c(-.1, .5, 2.0 + R_TIL + 1.5).fuse(c(.8, .5, 2.0), c(.8, 2.0 + R_TIL, 3.5 + R_TIL)).cut(lead)
    return c(0, 0, 6, True), solid(g.clean())


GLANDS = {"gland_F": (TOP[0], R_LOOM, Y_K, ODK, 1, True), "gland_R": (TOP[1], R_LOOM, 82.0, ODK, -1, True), "gland_A": (TOP[1], R_ANT, Y_ANT, 5.0, -1, False)}


def comp_tray():
    g = tile2(R0_, RC1, *TOP, c=6.0)
    s = flat(g, YO, YO + R_TIL).fuse(flat(g.difference(g.buffer(-R_TIL)), YO, Y_LID))
    f = YO + R_TIL
    s = s.fuse(*[cyl(3.6, (x, YO, Z_J + z), (x, Y_J, Z_J + z)) for x, z in J_HOLES], *[cyl(4.0, (x, YO, z), (x, Y_CAR, z)) for x, z in CAR_POSTS],
               *[flat(shapely.unary_union([shapely.Point(x, z).buffer(4.6), shapely.LineString([(x * .955 - z * .045, z * .955 + x * .045), (x * .955 + z * .045, z * .955 - x * .045)]).buffer(1.0)]).convex_hull, YO, TF + 1) for x, z in C_LUGS])
    s = s.fuse(*[cyl(3.8, (x, YO, z), (x, Y_LID, z)) for x, z in [pxz(*q) for q in LID_POSTS]])
    s = s.cut(box(-NX_HALF-.4, NX_HALF+.4, YO - 1, YO + 9, Z_J + 3.6, Z_J + 44.4), *[gland(*v)[0] for v in GLANDS.values()])
    x, z = pxz(INTAKE[1], INTAKE[0])
    return solid(s.cut(cyl(AIR_IN, (x, YO-1, z), (x, YO+R_TIL+1, z))).clean())


def carrier():
    """Over the board: open where the plugs are and wherever nothing stands on it."""
    g = tile2(R0_, RC1, *TOP, c=6.0).buffer(-R_TIL - 1.5)
    P = shapely.Polygon
    q = lambda x0, x1, z0, z1: P([(x0, z0), (x1, z0), (x1, z1), (x0, z1)])
    cut = [q(-51, 51, 160.5, 300), *[q(m * 24 - 13, m * 24 + 13, z, z + 22) for m in (1, -1) for z in (90.0, 118.0)]]
    cut += [shapely.Point(pxz(r, a)).buffer(5.2) for r, a in LID_POSTS]
    cut += [P([rt(a, r, t) for r, t in ((88, -10), (R_CAN - 2.5, -10), (R_CAN - 2.5, 10), (88, 10))]) for a in A_WING]          # the CAN pairs come up here
    for n, kind, a, r, t, wr, wt, *_ in CAR_ITEMS:
        if kind in ("can_if", "servo_if"):
            cut.append(P([rt(a, r + u, v) for u, v in ((5, -wt / 2 + 5), (wr - 5, -wt / 2 + 5), (wr - 5, wt / 2 - 5), (5, wt / 2 - 5))]))
    g = g.difference(shapely.unary_union(cut)).buffer(-1.5).buffer(1.5)
    f = Y_CAR + 1.6
    s = flat(max(g.geoms, key=lambda v: v.area) if hasattr(g, "geoms") else g, Y_CAR, f)
    s = s.fuse(*[pocket(a, r, t, wr, wt, y0, y0 + 4.0, f) for n, kind, a, r, t, wr, wt, y0, *_ in CAR_ITEMS])
    # Keep a through passage under the extractor. Retain the perimeter of
    # the PA12 carrier and the snap-fit pockets.
    x, z = pxz(FAN[1], FAN[0])
    s = s.cut(cyl(11.8, (x, Y_CAR - 1, z), (x, f + 1, z)))
    return solid(max(s.clean().Solids(), key=lambda v: v.Volume()))


# Ethernet and USB-C toward the front loom, 12 V toward the rear one
PORTS = {"dc": (-49.5, -40, 11, 14), "hdmi": (-34, -19, 6, 12), "usb_b": (-14.6, 0.3, 15.6, 17), "usb_a": (2, 17.7, 15.6, 17), "rj45": (20, 36.4, 13.5, 21), "usbc": (39, 47, 4, 8)}       # x from ... to, height, depth
ZP = Z_J + 80 + 1.4                     # face of the ports


def j401():
    s = box(-50, 50, Y_J, Y_J + 1.6, Z_J, Z_J + 80)
    for x0, x1, h, d in PORTS.values():
        s = s.fuse(box(x0, x1, Y_J - h, Y_J + .1, ZP - 1.4 - d, ZP))
    s = s.fuse(box(-35, 45, Y_J + 1.5, Y_J + 4.8, Z_J + 18, Z_J + 40), box(-36, 36, Y_J - 5, Y_J + .1, Z_J + 10, Z_J + 15))                                       # M.2 cards, module socket
    return solid(s)


def computer(k):
    k.add("comp_tray", comp_tray(), render="nylon", rho="pa12")
    for i, (x, z) in enumerate(C_LUGS):
        fixing(k, f"comp_screw{i}", ["comp_tray"], x, z, TF + 1, "L", 8, "B7 dial")
    k.add("heat_block", box(-NX_HALF, NX_HALF, YO, YO + BLOCK_T, Z_J + 4, Z_J + 44), render="alu", rho="al")
    k.link("heat_block", "comp_tray", "sealed in with silicone")
    k.add("j401", j401(), render="pcb", mass=0.115, kind="cots")
    k.add("orin_nx", box(-34.8, 34.8, Y_J - 9.0, Y_J - 5.2, Z_J + 1.5, Z_J + 46.5), render="motor_black", mass=0.028, kind="cots")
    k.link("orin_nx", "j401", "SO-DIMM socket, two clips")
    k.add("nx_pad", box(-20, 20, YO + BLOCK_T, Y_J - 9.0, Z_J + 4, Z_J + 44), render="tpu", mass=0.003, kind="consumable")
    k.link("orin_nx", "heat_block", "gap pad")
    for i, (x, z) in enumerate(J_HOLES):
        k.screw(f"j401_screw{i}", 3, (x, Y_J + 1.6, Z_J + z), (0, -1, 0), ["j401", "comp_tray"], end="insert", head="BHCS", L=8, tool_len=60, step="C computer on the bench")
    k.add("carrier", carrier(), render="nylon", rho="pa12")
    for i, (x, z) in enumerate(CAR_POSTS):
        k.screw(f"carrier_screw{i}", 3, (x, Y_CAR + 1.6, z), (0, -1, 0), ["carrier", "comp_tray"], end="insert", head="BHCS", L=8, tool_len=60, step="C computer on the bench")
    for it in CAR_ITEMS:
        unit_(k, lambda q: q, it, "carrier")
    k.add("router", box(-41.5, 41.5, Y_CAR + 1.6, Y_CAR + 26.0, 84.0, 158.0), render="motor_black", mass=0.130, kind="cots")
    k.link("router", "carrier", "reclosable tape")
    g = tile2(R0_, RC1, *TOP, c=6.0)
    k.add("comp_gasket", flat(g.difference(g.buffer(-R_TIL)), Y_LID, Y_LID + 1.0), render="rubber", mass=0.003, kind="consumable")
    f = Y_LID + 2.5
    a, r = FAN
    x, z = pxz(r, a)
    k.add("comp_cover", flat(g, Y_LID + 1., f).cut(cyl(AIR_OUT, (x, f-2., z), (x, f+1., z))), render="polycarb", rho="pc")
    # Manufacturer envelope, without the removable silicone corners.
    # Hub and spokes are a keep-out representation, no impeller kinematics.
    ring_ = blk(a, r-20., 0, 40., 40., f, f+11.).cut(cyl(18.5, (x,f-1.,z), (x,f+12.,z)))
    fan = ring_.fuse(cyl(8.5, (x, f+1., z), (x, f+10., z)),
                     blk(a, r-19., 0, 38., 1.6, f+9., f+10.),
                     blk(a, r-.8, 0, 1.6, 38., f+9., f+10.))
    holes = [rt(a, r+d, t) for d in (-16.,16.) for t in (-16.,16.)]
    # The kernel measures the full clamped thickness on the hole axis.
    # Drill the M3 keep-out with the cover, then open the factory fan holes
    # to the drawing clearance after the grip length is known.
    k.add("comp_fan", solid(fan.clean()), render="motor_black", mass=.010, kind="cots")
    for j,(u,v) in enumerate(holes):
        k.screw(f"fan_screw{j}", 3, (u, f-1.5, v), (0,1,0), ["comp_cover","comp_fan"], end="nut", washer=True,
                head="SHCS", L=19.5, tool_len=55, T=.12, step="C fan on the lid")
    for i, q in enumerate(LID_POSTS):
        x, z = pxz(*q)
        if i < 2:
            k.screw(f"comp_bolt{i}", 3, (x, Y_LID + 2.5, z), (0, -1, 0), ["comp_cover", "comp_tray", "plate_L"], head="SHCS", L=60, tool_len=120, step="B7 dial")
        else:
            k.screw(f"cover_screw{i}", 3, (x, Y_LID + 2.5, z), (0, -1, 0), ["comp_cover", "comp_tray"], end="insert", head="BHCS", L=8, tool_len=120, step="B7 dial")
    for n, v in GLANDS.items():
        k.add(n, gland(*v)[1], key="grommet", render="rubber", rho="tpu", kind="consumable")            # slit, sits on the lead and is pushed into the wall
    # plugs and leads inside: they lie one above the other in front of the ports
    P = {"usb_a": box(3, 16.7, 76.2, 82.6, ZP, ZP + 20), "usb_b": box(-13.6, -.7, 76.2, 82.6, ZP, ZP + 20), "rj45": box(22, 34.4, 70, 82.4, ZP, ZP + 21), "usbc": box(38.5, 47.5, 78.5, 83, ZP, ZP + 12), "dc": box(-49.5, -40, 73, 82.5, ZP, ZP + 13)}
    yr = Y_CAR + 13.0
    Q = {}
    Q["lan2"], Q["lan1"] = box(22, 34.4, yr - 6, yr + 6, 158, 179), box(3, 15.4, yr - 6, yr + 6, 158, 179)
    for i, x in enumerate((9.85, -7.15)):                           # USB for the two adapters, in the lower ports
        P[f"can{i}"] = box(x - 6.5, x + 6.5, 68.2, 74.6, ZP, ZP + 16)
        a = A_WING[i]
        Q[f"canp{i}"] = blk(a, R_CAN + 50.9, 0, 7.5, 9.0, Y_CAR + 6.0, Y_CAR + 14.0)
    k.add("plugs", compound([*P.values()]), render="nylon", mass=0.024, kind="cots")
    k.link("plugs", "j401", "plugged")
    k.add("plugs_top", compound([*Q.values()]), key="plugs", render="nylon", mass=0.012, kind="cots", part_of="plugs", pn="other ends of the same cables", price=0.001)
    k.link("plugs_top", "router", "plugged")
    for i in (0, 1):
        k.link("plugs_top", f"can_if{i}", "plugged")
        k.link("plugs_top", f"can_if{i}_p0", "plugged")
        k.link(f"can_lead{i}", f"can_if{i}_p1", "in its terminal")
        k.link(f"can_lead{i}", f"loom_{'FR'[i]}_L", "leaves it")
    for n, (pts, R, od) in lead_in().items():
        c = cable(pts, R, od)
        k.add(n, c, key="data_lead", render="nylon", mass=c.Volume() * DATA, kind="consumable", price=8.0 if n.startswith(("cam", "eth", "usbc")) else 2.0)
        if not n.startswith("can_"):
            k.link(n, "plugs", "moulded")
        k.link(n, "plugs_top", "moulded")
    g, o = pxz(R_ANT, TOP[1]), pxz(1, TOP[1] + 90)
    x, z = HOLE_ANT
    k.add("ant_lead", cable([(-34.0, Y_ANT, 79.5), (-48.0, Y_ANT, 79.5), (-66.0, Y_ANT, z0_(g, o, -66.0)), (g[0] + 22 * o[0], Y_ANT - 2, g[1] + 22 * o[1]), (-x, 76.0, z), (-x, 50.0, z)], [8.0, 8.0, 12.0, 10.0], 5.0),
          key="data_lead", render="nylon", mass=0.012, kind="consumable")
    for n in ("gland_A", "comp_tray", "router", "belt_panel_R"):
        k.link("ant_lead", n, "3 coaxial leads in a sleeve")
    k.add("ant_plugs", box(-34, -22, Y_ANT - 4, Y_ANT + 4, 75.5, 83.9).fuse(box(10, 22, Y_ANT - 4, Y_ANT + 4, 75.5, 83.9)), key="plugs", render="brass", mass=0.008, kind="cots", part_of="router", pn="angled SMA plugs", price=4.0, verified=False)
    k.link("ant_plugs", "router", "screwed on")
    k.link("ant_plugs", "ant_lead", "crimped")
    for a, b in (("cam_F", "usbc_lead"), ("cam_F", "eth_lead"), ("eth_lead", "usbc_lead"), ("cam_R", "dc_lead")):
        k.link(a, b, "side by side in one sleeve")


def z0_(g, o, x):
    """z at x on the line through g along o."""
    return g[1] + (x - g[0]) * o[1] / o[0]


def lead_in():
    """Leads in the housing: from the ends of the two looms to the plugs, and the rear camera's cable on its way to the wall."""
    x0, z0 = pxz(R_LOOM, A_IN)
    u = pxz(1, A_IN + 90)
    on = lambda x: ((x - x0) / u[0] * u[1] + z0)                     # height on the tangent at the loom's end
    yr = Y_CAR + 13.0
    d = {"cam_F": ([(x0, Y_K, z0), (69.5, Y_K, on(69.5)), (69.5, Y_K, ZP + 15.5), (16.8, Y_K, ZP + 15.5)], [14.0, 12.0], 4.5),
         "usbc_lead": ([(x0, Y_K + 1.3, z0), (64.0, Y_K + 1.3, on(64.0)), (64.0, Y_K + 1.3, ZP + 7), (47.6, Y_K + 1.3, ZP + 7)], [12.0, 9.0], 3.2),
         "eth_lead": ([(x0, Y_K - 3, z0), (75.0, 73.5, on(75.0)), (75.0, 73.5, 170.0), (47.0, 73.5, 187.5), (40.0, yr, 188.0), (28.2, yr, 188.0), (28.2, yr, 179.1)], [12.0, 10.0, 10.0, 5.0, 6.5], 3.2),
         "patch": ([(28.2, 76.2, ZP + 21.1), (28.2, 76.2, 187.0), (9.2, yr, 187.0), (9.2, yr, 179.1)], [7.5, 7.5], 3.2),
         "cam_R": ([(-x0, 82.0, z0), (-74.5, 80.0, on(74.5)), (-74.5, Y_K, ZP + 15.5), (-13.7, Y_K, ZP + 15.5)], [14.0, 12.0], 4.5),
         "dc_lead": ([(-x0, 82.0, z0), (-68.0, 82.0, on(68.0)), (-68.0, 77.7, ZP + 7), (-49.6, 77.7, ZP + 7)], [14.0, 10.0], 5.0)}
    yc = Y_CAR + 10.0
    q = lambda r, a, y: (pxz(r, a)[0], y, pxz(r, a)[1])
    for i, (x, sg) in enumerate(((9.85, 1), (-7.15, -1))):
        a = lambda b: 90 - sg * (90 - b)
        g = lambda r, t, y, sg=sg, A=a(A_WING[0]): (rt(A, r, sg * t)[0], y, rt(A, r, sg * t)[1])
        d[f"usb_can{i}"] = ([(x, 71.4, ZP + 16.1), (x, 71.4, 183.0), (sg * 42.0, 71.4, 183.0), (sg * 45.0, yc, 177.0), g(R_CAN + 54.6, 20.0, yc), g(R_CAN + 54.6, 4.6, yc)], [7.0, 8.0, 9.0, 12.0], 3.2)
        y = Y_K if i == 0 else 82.0
        d[f"can_lead{i}"] = ([q(R_LOOM - 4, a(51.5), y), g(95.0, -5.0, 86.0), g(95.0, -5.0, Y_CAR + 10.5), g(R_CAN + .5, -5.0, Y_CAR + 10.5)], [6.0, 6.0], 3.0)
    return d


A_IN = 55.0                            # the looms end here, inside the housing


STUD, Y_ST = (-83.0, -104.0), YO + BT + 16.5                         # z of the contactor's studs, their height
P_X = pxz(113.0, -33.0)                # where the harnesses pass the plates


def port(tag, t, y=Y_T, r=R_MOUTH):
    """Mouth of a terminal block (r larger: a point in front of it); t counted upward from the middle of its tray."""
    x, z = rt(A_T, r, t)
    return (x if tag == "eye" else -x, y, z)


def ring(a0, a1, r, y, step=24.0):
    """Corners and radii of a wire that follows an arc around the axle from a0 to a1; r and y may be functions of the angle."""
    n = max(1, math.ceil(abs(a1 - a0) / step))
    d = (a1 - a0) / n
    f = lambda q, a: q(a) if callable(q) else q
    P = []
    for i in range(n):
        a = a0 + (i + .5) * d
        x, z = pxz(f(r, a) / math.cos(math.radians(d / 2)), a)
        P.append((x, f(y, a), z))
    return P, [f(r, a0 + (i + .5) * d) for i in range(n)]


def turn(t, r, R=13.0, down=True):
    """A wire leaves the mouth t straight, turns with radius R and runs into the arc r: distance of the corner in front of the tray, angle where the arc begins."""
    for i in range(4000):
        K = r + .1 + .01 * i
        x = math.sqrt(K * K - t * t)
        b, d = math.degrees(math.asin(t / K)), math.degrees(math.acos(r / K))
        w = math.tan(math.radians(90 + (d - b if down else d + b)) / 2)
        if x - R_MOUTH > R * w + .3 and K * math.sin(math.radians(d)) > R * w + .3:
            return x, A_T + b - (d if down else -d)
    raise ValueError(t)


def lane(r, a0, R, up=True):
    """Corner of a wire that comes outward along the radius a0 and turns into the arc r; angle where the arc begins."""
    d = next(d for d in (.02 * i for i in range(50, 1500)) if r * math.tan(math.radians(d)) > R * math.tan(math.radians(90 + d) / 2) + .3)
    return pxz(r / math.cos(math.radians(d)), a0), a0 + (d if up else -d)


def wire_paths(side):
    """Wires of a bowl, left coordinates: name -> points, radii, diameter, look."""
    E, W, w = "eye", "eyeR", {}
    p = lambda i: 7.1 * i                                           # ports 7.1 apart
    up, lo = WT, -WT
    m = lambda P: [(-x, y, z) for x, y, z in P]
    r_ = lambda a: R_ARC[0] + (R_ARC[1] - R_ARC[0]) * min(1, max(0, (-20 - a) / 60))      # radius by the angle below the front (or rear) horizontal
    # battery connector, on its side behind the pack's end -> its two terminals
    for n, t, y, h in (("pack_plus", lo + p(2), Y_C - 7.5, Y_T), ("pack_minus", up - p(2), Y_C + 7.5, Y_T + 7.0)):
        e = _sbs(-42.4)
        w[n] = ([(e[0], y, e[1]), port(W, t, h, R_SBS), port(W, t)], [16.0], OD10, "orange")
    # minus from tray to tray under the hub
    xW, aW = turn(up + p(2), R_ARC[0])
    xE, aE = turn(lo + p(2), R_ARC[0])
    P, R = ring(180 - aW, 360 + aE, lambda a: r_(abs(a - 270) - 90), Y_M)
    w["minus"] = ([port(W, up + p(2)), port(W, up + p(2), Y_T - 1.5, xW), *P, port(E, lo + p(2), Y_T - 1.5, xE), port(E, lo + p(2))], [13.0, *R, 13.0], OD10, "orange")
    x, a = turn(up + p(1), R_ARC[0])
    P, R = ring(a, -20.0, R_ARC[0], Y_P)
    c, u = pxz(R_ARC[0], -20.0), pxz(1, -110.0)
    q = (c[0] + u[0] * (STUD[0] - c[1]) / u[1], Y_P, STUD[0])
    st = [(40.5, Y_ST, STUD[0])] if side == "L" else [(24.0, YO + 2.6, STUD[0]), (24.0, Y_P, STUD[0])]
    w["motor_plus"] = ([*st, q, *P[::-1], port(E, up + p(1), Y_T + 1.5, x), port(E, up + p(1))], [*([12.0] if side == "R" else []), 45.0, *R[::-1], 13.0], OD10, "orange")
    if side == "L":
        x, a = turn(lo, R_ARC[0])
        P, R = ring(180 - a, 270, lambda b: R_ARC[0] - 8 * min(1, max(0, (b - 200) / 60)), Y_P)
        w["battery_plus"] = ([port(W, lo), port(W, lo, Y_T + 1.5, x), *P, (35.0, Y_P, -126.0), (35.0, Y_ST, STUD[1] - 3)], [13.0, *R, 12.0], OD10, "orange")
    # looms: out of the plate, over the minus wire, up the lane; the rear one climbs over the pack's two wires
    yR = lambda a: Y_K + 12.5 * min(1, max(0, (a + 6) / 20)) - (10.0 if side == "L" else 0) * min(1, max(0, (a - 28) / 14))
    (cx, cz), a0 = lane(R_LOOM, -33.0, 15.0)
    for n, y in (("loom_F", lambda a: Y_K), ("loom_R", yR)):
        s0 = [(P_X[0], 66.5, P_X[1]), (P_X[0], Y_K, P_X[1]), (cx, Y_K, cz)]
        if side == "L":
            P, R = ring(a0, A_IN, R_LOOM, y, 12.0)
            e = pxz(R_LOOM, A_IN)
            pts, R = [*s0, *P, (e[0], y(A_IN), e[1])], [11.5, 15.0, *R]
        else:
            b = A_DC[0] if n == "loom_F" else 180 - A_DC[2]
            (kx, kz), a1 = lane(R_LOOM, b, 15.0, False)
            P, R = ring(a0, a1, R_LOOM, y, 12.0)
            e = pxz(114.0, b)
            pts, R = [*s0, *P, (kx, y(b), kz), (e[0], 77.0 if n == "loom_F" else 80.0, e[1])], [11.5, 15.0, *R, 15.0]
        w[n] = (pts if n == "loom_F" else m(pts), R, ODK, "nylon")
    ts = SHOW[1] if side == "L" else -25.9
    out = lambda t: math.sqrt((R_LOOM - 2.5) ** 2 - t * t)
    for n, a, b, od, look in (
            ("tail_minus", port(E, lo - p(2)), port(E, lo - p(2), Y_K, out(lo - p(2))), 4.0, "orange"), ("tail_plus", port(E, up + p(2)), port(E, up + p(2), Y_K, out(up + p(2))), 4.0, "orange"),
            ("tail_bus", port(W, lo + p(1)), port(W, lo + p(1), yR(13.0) - 2.0, out(lo + p(1))), 4.0, "orange"),
            ("tail_res", (*pxz(131.0, A_RES)[:1], 78.0, pxz(131.0, A_RES)[1]), (*pxz(R_LOOM - 2.5, A_RES)[:1], Y_K, pxz(R_LOOM - 2.5, A_RES)[1]), 3.0, "orange"),
            ("tail_shoulder", (*pxz(R_LOOM + 2.5, ts)[:1], Y_K, pxz(R_LOOM + 2.5, ts)[1]), (*pxz(180.0, ts)[:1], 77.0, pxz(180.0, ts)[1]), 5.0, "nylon")):
        w[n] = ([a, b], [], od, look)
    return w


COMBS = (("minus", -39.0), ("minus", 219.0), ("loom_F", 28.0), ("loom_R", 195.0))         # clips on the plate: wire, angle


def comb(P, R, od, deg):
    """Clip around a wire where its path crosses the ray at deg; the mouth is 0.8 of the wire, it snaps in from outside."""
    w = path(P, R)
    q = min((w.positionAt(i / 600) for i in range(601)), key=lambda p: abs((math.degrees(math.atan2(p.z, p.x)) - deg + 180) % 360 - 180) + (90 if math.hypot(p.x, p.z) < 125 else 0))
    n = min((i / 600 for i in range(601)), key=lambda i: (w.positionAt(i) - q).Length)
    t = w.tangentAt(n)
    m = Vector(-t.z, 0, t.x).normalized() * (od / 2 + 2.0)
    u = Vector(t.x, 0, t.z).normalized() * 4.5
    c = [(q + u + m), (q - u + m), (q - u - m), (q + u - m)]
    return solid(extrude_xz([(p.x, p.z) for p in c], YO, q.y + .3 * od).cut(cyl(od / 2 + .2, q - t * 9, q + t * 9)))


def wires(k):
    ends = {"pack_plus": ("sbs_body", "wago_plus_eyeR"), "pack_minus": ("sbs_body", "wago_minus_eyeR"), "minus": ("wago_minus_eyeR", "wago_minus_eye"), "motor_plus": ("wago_plus_eye",), "battery_plus": ("wago_plus_eyeR",),
            "loom_F": ("harness_F",), "loom_R": ("harness_R",), "tail_minus": ("wago_minus_eye", "loom_F"), "tail_plus": ("wago_plus_eye", "loom_F"), "tail_bus": ("wago_plus_eyeR", "loom_R"),
            "tail_shoulder": ("loom_F",), "tail_res": ("loom_F",)}
    for i, (n, deg) in enumerate(COMBS):
        P, R, od, _ = wire_paths("L")[n]
        k.both(f"comb{i}", comb(P, R, od, deg), "LR", key="comb", render="nylon", rho="pa12")
        k.link2(f"comb{i}_{{s}}", "plate_{s}", "structural acrylic", "LR")
        k.link2(f"comb{i}_{{s}}", f"{n}_{{s}}", "snapped in", "LR")
    for side, f in (("L", lambda q: q), ("R", c2)):
        o = "FR" if side == "L" else "RF"
        for n, (P, R, od, look) in wire_paths(side).items():
            m = f"{n}_{side}"
            s = cable(P, R, od) if len(P) > 2 else cyl(od / 2, P[0], P[1])
            k.add(m, f(s), key="loom" if look == "nylon" else "wire", render=look, mass=s.Volume() * 3.0e-6 * (.6 if od > 8 else 1), kind="consumable")
            for e in ends[n]:
                k.link(m, {"harness_F": f"harness_{o[0]}", "harness_R": f"harness_{o[1]}"}.get(e) or (f"{e}_{side}" if not e.startswith("wago") else f"{e}{side}"), "crimped, plugged or spliced")
        k.link(f"tail_res_{side}", "precharge" if side == "L" else "brake_res", "soldered")
        k.link(f"tail_shoulder_{side}", "relay_coil" if side == "L" else "ptc_12v", "plugged")
        k.link(f"motor_plus_{side}", "contactor_studs" if side == "L" else "clamp", "lug" if side == "L" else "soldered")
    k.link("battery_plus_L", "contactor_studs", "lug")
    for a, bs in (("loom_F_L", ("gland_F", "comp_tray", "cam_F", "usbc_lead", "eth_lead")), ("loom_R_L", ("gland_R", "comp_tray", "dc_lead", "cam_R"))):
        for b in bs:
            k.link(a, b, "through the wall, then to the plugs")
    k.link("loom_F_R", "tray_top_R", "soldered to the converters")
    k.link("loom_R_R", "tray_top_R", "crimped to the fuse holders")


SPEC["pad"] = dict(pn="gap pad 1 mm, 3 W/mK (sheet)", supplier="Mouser", price=2.0, material="silicone gap pad")


# ------------------------------------------------------------------------------------------------ light seams on the rims
T_LIP = 2.0
SPEC.update({
    "rim_strip": dict(pn="preformed carbon arc 2.9 x 1.5 mm, mean radius 285.75, arc length 1007.4 mm", supplier="model shops", price=24.0, verified=False, source="estimate only, quote required for precurved laminate, sealed edges"),
    "led_line": dict(pn="custom 3 x 2 mm 12 V FCOB with inward face pads, 1.15 m", supplier="RFQ", price=25.0, verified=False,
                     source="prototype estimate, pad order and tooling differ between sides, see LED_FLEX.md"),
})


def seams(k):
    """The LED and the carbon bridge sit side by side under the lip. The radial wall of the LED track is continuous."""
    b = R_RIM[2]
    k.both("led_line", revolve_y([(b, YP), (b + 2.0, YP), (b + 2.0, YO - T_LIP), (b, YO - T_LIP)]).intersect(sector(200.0, 300.0, A_LINE + .3, 180.0 - A_LINE - .3, YP - 1, YO + 1, 24)), "LR", render="led", mass=0.016, kind="consumable")
    for i in range(5):
        if i in (0, 4):
            k.link2("led_line_{s}", f"plate_rim_{{s}}{i}", "its own tape, removable", "LR")
        k.link2("rim_strip_{s}", f"plate_rim_{{s}}{i}", "removable mounting tape 0.1 mm under the lip", "LR")
    k.both("rim_strip", solid(strip()), "LR", render="carbon", mass=0.009, kind="consumable")
    k.link2("led_line_{s}", "rim_strip_{s}", "its own tape and silicone: one piece", "LR")
    from light_flex import harness
    harness(k)


# ------------------------------------------------------------------------------------------------ belly drawers (front coordinates)
DX = (4.0, 150.0)
DY = 56.0
RUNNER = (-164.5, -159.0)              # z of the strips on which the drawers slide along the flanges of the pan: above its press nuts, which stand 1 mm into their way
DZ = (-176.0, -91.5)                   # outside: floor, lid
TS = 1.0
Y_FACE = (-54.0, 33.0)                 # the belt panels leave the strip of the arm open; 6 mm to the plate, farther out more: behind_rim()
X_BOLT, Y_KNOB, Z_KNOB, R_CRANK, Y_TIP = 144.0, -10.0, -113.0, 8.5, 63.3        # two bolts across the drawer go 3.3 mm into the side plates; a quarter turn of the knob draws them in by R_CRANK, clear of the walls: so the lock goes in from above
X_LATCH = 232.0                        # floor of the recess with the knob
SPEC.update({
    "drawer": dict(SHEET, material="5052-H32 sheet 1 mm", process="laser cut, bend, tabs of the corners bonded (epoxy) and held by two blind rivets 2.4 each, press PEM nuts", price=36.0, qty_note="front and rear equal, for cargo"),
    "drawer_face": dict(PRINT, price=38.0),
    "latch": dict(PRINT, price=6.0, qty_note="knob, 34 mm wide"),
    "latch_shaft": dict(material="EN AW-6061-T6 rod 6 h9", process="turn one end 4 x 1.5, file a flat, M3 x 9 in the other", finish="none", price=6.0),
    "latch_crank": dict(material="1.4301 sheet 1.5 mm, 2 dowel pins 3 mm", process="laser; pins and shaft riveted over, flush", finish="none", price=9.0),
    "latch_bolt": dict(material="7075-T6 plate 6 mm", process="waterjet, mill the end to half its thickness, turn the last 12 mm round", finish="anodise hard", price=18.0),
    "latch_case": dict(PRINT, price=9.0),
    "latch_cover": dict(PRINT, price=5.0),
    "latch_ball": dict(pn="ball plunger, smooth body 4 x 6, for pressing in, 6 N", supplier="Ganter GN 614 / Halder EH 22080", price=2.5),
    "drawer_runner": dict(pn="UHMW-PE sheet 1.5 mm with adhesive, 5.5 x 36", supplier="McMaster", price=1.0),
    "slide_tape": dict(pn="UHMW-PE film tape 0.5 mm, 100 wide", supplier="McMaster", price=9.0),
    "imu": dict(pn="DAMIAO DM-IMU-L1 (BMI088, USB / CAN)", supplier="DAMIAO", price=35.0, verified=True, source="vendor drawing: 36 x 26 x 9, 31 x 22 holes, 11.5 g"),
})
CARGO = dict(drawer=1.5, bay=1.0, all=I.CARGO)          # kg, limit of use: strength (iface.py) and centre of mass (calc_body.py)
SPEC["cargo_label"] = dict(pn=f"printed polyester label: MAX {CARGO['bay']:.0f} kg HERE, {CARGO['all']:.0f} kg IN THE WHOLE ROBOT", supplier="label printer", price=1.0, material="polyester 0.1 mm")
FACE_SCREWS = ((-50.0, 1), (24.0, 1), (-26.0, -1), (24.0, -1))               # y, from above or from below, on both flanges in front of the drawer; the lower ones between the tongues of the pan
X_FL = DX[1] + 6.5


def drawer():
    """Floor and top edge of the front wall end in 12 mm flanges that carry the face; the wall is open toward the nose below the bolts, for cargo. All top edges are turned over, the corners have tabs
    outside: in a hard landing 1.5 kg lean on one wall (calc_modules.py)."""
    (x0, x1), (z0, z1), y, t = DX, (DZ[0], DZ[1] - TS), DY, TS
    s = box(x0, x1, -y, y, z0, z1).cut(box(x0 + t, x1 - t, -y + t, y - t, z0 + t, 0))
    s = s.fuse(*[box(x1 - t, b, *v, a, a + t) for a in (z0, z1 - t) for b, v in ((x1 + 12, (-y, 31)), (x1 + 8, (30, y)))])        # the arm passes in front of the short part
    s = s.fuse(box(x0, x0 + 10, -y, y, z1 - t, z1), box(x1 - 8, x1, -y, y, z1 - t, z1), *[box(*q, *sorted((m * y, m * (y - 6))), z1 - t, z1) for q in ((x0, x0 + 30), (x1 - 30, x1)) for m in (1, -1)])
    s = s.fuse(*[box(*q, *sorted((m * y, m * (y - 10))), z0 + t, z1 - t) for q in ((x0 - t, x0), (x1, x1 + t)) for m in (1, -1)])
    s = s.cut(box(x0 + 30, x1 - 30, -y - 1, y + 1, -126, 0))                       # low sides: easy to reach into
    return solid(s.cut(extrude_yz(rrect(-12.0, -148.5, 76, 35, 8), x1 - 3, x1 + .5), cyl(3.05, (X_BOLT, -60, Z_KNOB), (X_BOLT, 60, Z_KNOB)), cyl(3.3, (x1 - 2, Y_KNOB, Z_KNOB), (x1 + 1, Y_KNOB, Z_KNOB))).clean())


def extrude_yz(p, x0, x1):
    """Outline (y, z) to a prism x0 ... x1."""
    return rot_z90(extrude_xz([(y, z) for y, z in p], -x1, -x0))


def rot_z90(s):
    """x -> y, y -> -x."""
    return s.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 90)


def drawer_face():
    y0, y1 = Y_FACE
    a0, a1 = -36.6, -18.0
    skin = sector(284.8, S.BELT_R, a0, a1, y0, y1, 12)
    x, z = pxz(286, a0)
    p = [(DX[1], -175.6), (x, z), pxz(286, a1 - 0.6), (DX[1], -91.5)]
    shell = extrude_xz(p, y0, y1).cut(extrude_xz([(DX[1] - 1, -174.0), (x, z + 2.0), (400, z + 2.0), (400, 0), (DX[1] - 1, 0)], y0 + 1.6, y1 - 1.6))
    s = shell.fuse(skin)
    s = s.fuse(box(X_LATCH - 2.4, X_LATCH, y0, y1, -168, -92).intersect(cyl(285, (0, -70, 0), (0, 70, 0))))
    s = s.fuse(cyl(20.0, (X_LATCH - 1, Y_KNOB, Z_KNOB), (300, Y_KNOB, Z_KNOB)).intersect(cyl(285.5, (0, -70, 0), (0, 70, 0))), cyl(6.0, (X_LATCH - 10, Y_KNOB, Z_KNOB), (X_LATCH, Y_KNOB, Z_KNOB)), cyl(3.5, (X_LATCH - 7, Y_KNOB + 12, Z_KNOB), (X_LATCH, Y_KNOB + 12, Z_KNOB)))
    s = s.cut(cyl(18.5, (X_LATCH, Y_KNOB, Z_KNOB), (320, Y_KNOB, Z_KNOB)), cyl(3.1, (X_LATCH - 11, Y_KNOB, Z_KNOB), (320, Y_KNOB, Z_KNOB)), cyl(2.0, (X_LATCH - 6, Y_KNOB + 12, Z_KNOB), (X_LATCH + 1, Y_KNOB + 12, Z_KNOB)))
    s = s.fuse(extrude_xz(p, y0, Y_BACK + 1.6).intersect(tube(R_BACK - 1.6, 285.5, (0, -70, 0), (0, 70, 0))))
    s = s.cut(behind_rim()).fuse(edge_lip(a0 + .3, a1 - .3))
    s = s.cut(box(DX[1] - 1, DX[1] + 1.2, -60, 0.4 - DY + 10, -200, 0))         # tab at the corner of the drawer
    room = box(0, 400, y0 - 6, y1, -181, 0)                         # with the lip
    # The left pads translate past the opposite wheel's rear land. Keep the
    # same 5.5 mm centre-to-edge distance as on the free end of the upper pad.
    # With the Ø4 insert this leaves a 3.5 mm wall and 1.2 mm running clearance.
    pad_start = min(y for y, _ in FACE_SCREWS) - 5.5
    if pad_start < -DY or YP - H_BACKING <= DY:
        raise ValueError("drawer or screw pad exceeds the rear backing clearance")
    for y, up in FACE_SCREWS:                                       # pads for the flanges of the drawer
        z0, z1 = (DZ[1] - 2 * TS - 10, DZ[1] - 2 * TS) if up > 0 else (DZ[0] + TS, DZ[0] + TS + 10)
        s = s.fuse(box(DX[1] + 1, DX[1] + 12, *((pad_start, y + 5.5) if y < 0 else (y - 5.5, 32)), z0, z1))
    s = s.cut(box(DX[1] - 5, DX[1] + 13, -DY - .2, 31.2, DZ[0] - 9, DZ[0] + TS), box(DX[1] - 5, DX[1] + 8.4, 31, 47, DZ[0] - 9, DZ[0] + TS), box(DX[1] - 5, DX[1] + 13, -DY - .2, 47, DZ[1] - 2 * TS, 0))
    s = max(s.clean().Solids(), key=lambda q: q.Volume())
    return solid(s.intersect(room).clean())


LATCH_AT = [(Y_KNOB + a, Z_KNOB + b) for a in (18.5, -18.5) for b in (9.5, -9.5)]          # its screws


def latch():
    """The lock of a drawer, shut: {name: shape}. The load of the drawer goes across the bolts, and shut they stand on the dead centre of the crank: neither a pull on the drawer nor a blow along the
    bolts gives it a moment. It has to turn by 52 deg before the first bolt has left its plate; stops in the case end its way at 0 and 90 deg."""
    x, y, z, r, xl = X_BOLT, Y_KNOB, Z_KNOB, R_CRANK, X_LATCH
    c = lambda q, a, b, dy=0.0, dz=0.0: cyl(q, (a, y + dy, z + dz), (b, y + dy, z + dz))
    turn = lambda s, a: s.rotate(Vector(0, y, z), Vector(1, y, z), a)
    bar = lambda a, b, w, l: box(a, b, y - l, y + l, z - w, z + w).fuse(c(w, a, b, l), c(w, a, b, -l))
    out = {"latch": solid(bar(xl + .3, xl + 16, 4.5, 12.5).fuse(c(7.5, xl + .3, xl + 14)).cut(c(3.05, xl, xl + 11), c(1.6, xl, xl + .9, 12.0)).clean()),
           "latch_shaft": solid(c(3.0, x + 4.8, xl + 11).fuse(c(2.0, x + 3.3, x + 5)).clean()),
           "latch_crank": solid(bar(x + 3.3, x + 4.8, 3.5, r).fuse(c(5.0, x + 3.3, x + 4.8), c(1.5, x + .1, x + 3.4, r), c(1.5, x - 2.9, x + 3.4, -r)).cut(c(2.0, x, x + 6)).clean())}
    for i, (m, a, b) in enumerate(((1, x + .1, x + 3), (-1, x - 3, x - .1))):                          # each has its half of the thickness at the crank
        g = lambda u, v, z0, z1, a=a, b=b: box(a, b, *sorted((y + m * u, y + m * v)), *sorted((z + m * z0, z + m * z1)))
        end = abs(m * Y_TIP - y)
        s = g(r - 3.4, r + 3.6, -3, r + 3.8).cut(g(r - 1.6, r + 1.6, -1.65, r + 1.65)).fuse(g(r + 3.5, end - 12, -3, 3, x - 3, x + 3))
        tip = [(end - 12.1, 0), (end - 12.1, 3.0), (end - 1.2, 3.0), (end, 1.8), (end, 0)]
        out[f"latch_bolt{i}"] = solid(s.fuse(revolve_y([(q, y + m * u) for u, q in tip]).translate(Vector(x, 0, z))).clean())
    swing = [turn(bar(x + 3.1, x + 6, 3.8, r), a) for a in range(0, 91, 9)]                              # the way of the crank and no more
    body = box(x - 3.2, x + 5, y - 23, y + 23, z - 14, z + 14).fuse(box(x - 3.2, x + 5, -54.8, 54.8, z - 5, z + 5))
    out["latch_case"] = solid(body.cut(box(x - 4, x + 3.2, y - r - 4, y + r + 4, z - 12.6, z + 12.6), box(x - 4, x + 3.2, -60, 60, z - 3.15, z + 3.15), *swing).clean())
    cover = box(x - 4.7, x - 3.2, y - 23, y + 23, z - 14, z + 14).fuse(box(x - 4.7, x - 3.2, -54.8, 54.8, z - 5, z + 5))
    out["latch_cover"] = solid(cover.clean())
    out["latch_ball"] = solid(c(2.0, xl - 6, xl, 12.0).fuse(cq.Solid.makeCone(1.4, .6, .9, Vector(xl, y + 12, z), Vector(1, 0, 0))).clean())
    return out


def drawers(k):
    x0, x1 = DX
    fl = DZ[0] + TS
    for t, f in (("F", lambda q: q), ("R", c2)):
        k.add(f"drawer_{t}", f(drawer()), key="drawer", rho="al")
        k.add(f"drawer_face_{t}", f(drawer_face()), key="drawer_face", render="nylon", rho="pa12")
        for n, q in latch().items():
            k.add(f"{n}_{t}", f(q), key=n.rstrip("01"), **{"latch_ball": dict(render="steel", mass=.0006, kind="cots"), "latch_crank": dict(render="steel", rho="steel"), "latch_shaft": dict(rho="al"),
                                                          "latch_bolt0": dict(rho="al7075"), "latch_bolt1": dict(rho="al7075")}.get(n, dict(render="nylon", rho="pa12")))
        sg = 1 if t == "F" else -1
        for i, (y, z) in enumerate(LATCH_AT):
            k.screw(f"latch_screw_{t}{i}", 3, (sg * (X_BOLT - 4.7), sg * y, z), (sg, 0, 0), [f"latch_cover_{t}", f"latch_case_{t}", f"drawer_{t}"], end="pem", head="BHCS", L=12, tool_len=60, step="D drawers on the bench")
        k.screw(f"knob_screw_{t}", 3, (sg * (X_LATCH + 16), sg * Y_KNOB, Z_KNOB), (-sg, 0, 0), [f"latch_{t}", f"latch_shaft_{t}"], head="FHCS", L=10, step="D drawers on the bench")
        for i, (a, m) in enumerate((a, m) for a in (10.0, 88.0) for m in (1, -1)):
            k.add(f"drawer_runner{i}_{t}", f(box(a, a + 36, *sorted((m * DY, m * (DY + 1.5))), *RUNNER)), key="drawer_runner", render="nylon_light", mass=0.0006, kind="consumable")
        k.add(f"slide_tape_{t}", f(box(x0 + 1, x1 - 1, -50, 50, ZB[1], DZ[0])), key="slide_tape", render="nylon_light", mass=0.009, kind="consumable")
        k.add(f"cargo_label_{t}", f(box(x0 + TS, x0 + TS + .1, -24, 24, -163, -133)), key="cargo_label", render="nylon_light", mass=0.0003, kind="consumable")        # on the inner wall: seen as soon as it is pulled out
    k.link2("latch_shaft_{s}", "latch_crank_{s}", "riveted over")
    k.link2("latch_shaft_{s}", "drawer_face_{s}", "turns in it")
    k.link2("latch_crank_{s}", "latch_case_{s}", "turns between its stops")
    k.link2("latch_case_{s}", "drawer_{s}", "ends bonded to the side walls with structural epoxy, 0.2 mm")
    k.link2("latch_ball_{s}", "drawer_face_{s}", "press fit")
    k.link2("latch_ball_{s}", "latch_{s}", "holds it shut")
    for i in (0, 1):
        k.link2(f"latch_bolt{i}_{{s}}", "latch_crank_{s}", "pin in a slot")
        k.link2(f"latch_bolt{i}_{{s}}", "latch_case_{s}", "slides in it")
        k.link2(f"latch_bolt{i}_{{s}}", "drawer_{s}", "slides in it")
        k.link(f"latch_bolt{i}_F", f"plate_{'LR'[i]}", "in its hole, a quarter turn of the knob draws it out")
        k.link(f"latch_bolt{i}_R", f"plate_{'RL'[i]}", "in its hole, a quarter turn of the knob draws it out")
    for i, (y, up) in enumerate(FACE_SCREWS):
        z = DZ[1] - TS if up > 0 else DZ[0]
        k.screw2(f"face_screw_{{s}}{i}", 3, (X_FL, y, z), (0, 0, -up), ["drawer_{s}", "drawer_face_{s}"], end="insert", head="BHCS", L=6, tool_len=80, step="D drawers on the bench")
    k.add("imu", box(-18, 18, -13, 13, ZD[1], ZD[1] + 9), render="motor_black", mass=0.0115, kind="cots")       # middle of the deck, 80 mm under the axle
    k.link("imu", "deck", "bonded with structural acrylic")


# ------------------------------------------------------------------------------------------------ mast: LiDAR on two rods, rack and servo
def clear_top(grow=0.0):
    """What the tips of the arms leave to the middle of the body, everywhere under the ball's outline."""
    r = S.ARM_L - S.TIP_R - 4.0 - grow
    return cyl(285.5 - grow, (0, -80, 0), (0, 80, 0)).intersect(cyl(r, (S.PIVOT_X, -80, 0), (S.PIVOT_X, 80, 0))).intersect(cyl(r, (-S.PIVOT_X, -80, 0), (-S.PIVOT_X, 80, 0)))


YW = 33.0                              # outside of the centre box
X_ROD, Y_ROD, Z_ROD = -44.5, 20.0, (59.0, 256.0)
Z_LID = 260.0                          # base plane of the LiDAR, which hangs upside down
GUIDE = (180.5, 215.0)
PIN = (-13.1, 181.5)                   # axis of the pinion, x z
Z_FOOT, GUIDE_SIDE = 165.0, (-58.2, 170.5, 209.5)          # x, z of the guide block's screws in the side walls
GUIDE_AT = ((7.0, 187.0), (-7.0, 187.0), (7.0, 209.0), (-7.0, 209.0), (17.0, 170.5), (-17.0, 170.5))
BAY_AT = [(m * y, z) for y, z in ((24.0, 72.0), (24.0, 90.0), (25.0, -62.0)) for m in (1, -1)]         # y, z of the screws of the bays in the mast box: press nuts beside a bend
SPEC.update({
    "mast_box": dict(SHEET, material="5052-H32 sheet 2 mm", price=27.0),
    "guide_block": dict(PRINT, price=26.0, fit="4 x 12 H7 for the bushings, reamed"), "servo_clip": dict(PRINT, price=3.0),
    "rod_pad": dict(material="POM-C", process="mill or print", finish="none", price=4.0),
    "pad_spring": dict(pn="compression spring 4.8 x 0.5 x 25, about 0.6 N/mm, pressed to 16 mm (5 N)", supplier="Gutekunst / Misumi", price=1.0, verified=False, source="any spring of this size"),
    "bushing": dict(pn="igus iglidur G GSM-1012-10", supplier="igus", price=1.4, verified=True, source="igus catalogue: 10 x 12 x 10, press fit H7, dry running"),
    "rod": dict(material="7075-T6 rod 10 h9", process="cut, two flats with cross holes, M4 in the lower end", finish="hard anodise", price=11.0, qty=2,
                qty_note="two built in, two spare", note="the LiDAR's head gives 21 mm and comes back; bent after a fall: change both"),
    "rack": dict(PRINT, price=17.0, qty_note="rack, eye and tail in one print, teeth m 1.5"),
    "mast_stop": dict(sub="wheel", material="POM-C", process="mill, lower side round (r 58), bond", finish="none", price=3.0, note="sub: lies on the ring, in the room kept free for the drives, as the ring itself; the lowered mast rests on the ring with them; the servo presses it down with 40 N"),
    "pinion": dict(material="POM-C", process="gear m 1.5 z 17, 14 wide, screwed to the servo horn (4 x M2.5)", finish="none", price=14.0),
    "servo": dict(pn="Feetech STS3250-C001 (12 V, 1:345)", supplier="Feetech / OpenELAB", price=104.0, verified=True, source="dealer's copy of the maker's data: 45.22 x 24.72 x 35, 74.5 g, stall 50 kg cm at 12 V, steel gears, 25T; same size, bus and horn as the ST3215 (30 kg cm)",
                  note="holds the lowered mast down when the robot lands on its back: 273 N at the teeth (calc_modules.py); downwards the mast stands on its stops"),
    "lidar": dict(pn="Livox Mid-360", supplier="Livox / DJI", price=559.0, verified=True, source="Livox drawing: 65 x 65 x 60, 265 g, 4 x M3 on 48 x 36, M12 plug"),
    "lidar_plug": dict(pn="M12-A 12 pin angled splitter cable for Mid-360, 0.3 m", supplier="Livox dealers", price=35.0, verified=False, source="size of a usual angled M12 plug"),
    "lidar_bracket": dict(material="5052-H32 sheet 3 mm", process="laser cut, bend, press PEM nuts", finish="black anodise", price=14.0),
    "mast_cap": dict(PRINT, price=24.0),
})


R_STEP = 14.0                          # the side walls' step from the front bay's wall up to the mast


def mast_box():
    """Stands on the ring between the drives, which it straddles, and carries the bays. The drives are the axle: in a hard landing they turn by up to 11 mrad against the frame, and the plates shift by 0.6 mm
    against each other. Whatever ties them beside the axle breaks, and what hangs beside one plate swings on it as on a leaf spring (calc_drop.py)."""
    (a, b), w, zs = XB, YW, -40.0
    s = fuse(box(-b, -a, -w, w, Z_BAY, 214), box(a, b, -w, w, Z_BAY, 97), *[box(-b, 38, *sorted((m * (w - T), m * w)), zs, 214) for m in (1, -1)], *[box(37, b, *sorted((m * (w - T), m * w)), zs, 97) for m in (1, -1)])
    s = s.cut(cyl(62.5, (0, -50, 0), (0, 50, 0)), box(-62.5, 62.5, -50, 50, -90, 0))      # comes from above over the ring; 2.5 mm around the drives
    s = s.fuse(*[box(37.5, 38 + R_STEP, *sorted((m * (w - T), m * w)), 96.5, 97 + R_STEP).cut(cyl(R_STEP, (38 + R_STEP, -50, 97 + R_STEP), (38 + R_STEP, 50, 97 + R_STEP))) for m in (1, -1)])
    s = s.cut(*[mast_pin(m, n) for m in (1, -1) for n in (1, -1)], *[extrude_xz(rrect(*q, 12), -40, 40) for q in ((4.0, 184.0, 52.0, 44.0), (-8.0, 113.0, 68.0, 46.0))], extrude_yz(rrect(0, 132, 36, 56, 9), -b - 1, -a + 1))
    return solid(s.clean())


def lug_pads():
    """Double the walls on the ring's lugs: the bays pull at the wall 28 mm below the lower ones, and a blow on the raised head goes through the upper ones (calc_drop.py)."""
    return [box(*sorted((m * X_LUG, m * XB[0])), -26, 26, *sorted((n * 27, n * 56))).cut(mast_pin(m, n)) for m in (1, -1) for n in (1, -1)]


def guide_block():
    z0, z1 = GUIDE
    x, z = PIN
    s = box(-XB[0], -36.6, -YW + T, YW - T, z0, z1).fuse(box(-XB[0], -52.5, -YW + T, YW - T, Z_FOOT, z0 + 1))      # foot behind the rods, screws in three walls: a blow on the raised head has to bend the rods, not to tear out the inserts (calc_body.py)
    zb = z - 12.6
    s = s.fuse(box(-37, 30.5, -30.8, 3.5, zb - 3.4, zb), box(-37, -23.6, -30.8, 3.5, zb - 3.4, z + 12.4), box(22.4, 30.5, -30.8, 3.5, zb - 3.4, z + 12.4))
    for m in (1, -1):
        s = s.cut(cyl(6.4, (X_ROD, m * Y_ROD, z0 + 10), (X_ROD, m * Y_ROD, z1 - 10)), cyl(6.0, (X_ROD, m * Y_ROD, z0 - 1), (X_ROD, m * Y_ROD, z0 + 10)), cyl(6.0, (X_ROD, m * Y_ROD, z1 - 10), (X_ROD, m * Y_ROD, z1 + 1)))
    x0, x1, a, b = PAD
    return solid(s.cut(box(-20, 18, -24, -4, 150, zb + 1), box(-57, -41, -10, 10, z0 + 8, z1 - 8), box(x0 - .15, x1 + .15, -40, 40, a - .15, b + .15)).clean())


PAD = (-54.5, -46.5, 192.0, 204.0)         # x, z of the shoes: they slide along y in the middle of the guide block


def rod_pads():
    """Two shoes with a spring between them. Each touches its rod under 45 deg and so takes the play of the bushings out along x and along y; without them the LiDAR nods by 0.2 deg.
    They go in from the sides before the rods."""
    x0, x1, z0, z1 = PAD
    q = 5.0 * math.sqrt(.5)
    c = (X_ROD - q, Y_ROD - q)                                      # where the 45 deg face touches the rod
    out = []
    for m in (1, -1):
        p = [(x0, 5.0), (x1, 5.0), (x1, c[1] - (x1 - c[0]) - .02), (x0, c[1] + (c[0] - x0) - .02)]                   # x, y
        s = cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon([Vector(x, m * y, z0) for x, y in p], close=True)), Vector(0, 0, z1 - z0))
        out.append(solid(s.cut(cyl(2.9, ((x0 + x1) / 2, m * 4, (z0 + z1) / 2), ((x0 + x1) / 2, m * 8, (z0 + z1) / 2)))))
    a = ((x0 + x1) / 2, (z0 + z1) / 2)
    return out, tube(1.9, 2.4, (a[0], -8, a[1]), (a[0], 8, a[1]))


Z_PIN = 17                             # teeth of m 1.5: fewer would need more than one turn for the way of the mast, and the servo loses count of its turns when switched off
Y_TOOTH = (8.3, 22.3)
R_PIN = .75 * Z_PIN
SERVO = dict(kgcm=50.0, rpm=75.0)       # stall, no load, at 12 V


def rack():
    zp = 1.5 * math.pi
    xt = PIN[0] - R_PIN
    z0, z1 = 57.0, 219.5
    pts = [(-34.0, z0), (-34.0, z1), (xt - 1.9, z1)]
    n = int((215.0 - z0) / zp)
    q = [(xt - 1.9, z1)]
    zc = PIN[1] + zp / 2                                              # a gap of the rack faces the pinion at its axis
    for i in range(40, -40, -1):
        c = zc + i * zp
        if z0 + 2 < c - 2 and c + 2 < 205.5:                       # above it hangs the LiDAR
            q += [(xt - 1.9, c + 1.8), (xt + 1.4, c + .60), (xt + 1.4, c - .60), (xt - 1.9, c - 1.8)]
    q += [(xt - 1.9, z0)]
    s = extrude_xz(pts[:2] + q, *Y_TOOTH)
    eye = box(-52, -34, 9, 28, 216.6, 221).cut(cyl(5.0, (X_ROD, Y_ROD, 200), (X_ROD, Y_ROD, 240)))
    tail = box(-50.5, -38, -26, 26, 50, 59).fuse(box(-40, -30, 9, 19, 52, 58.9))
    k_ = cyl(62.3, (0, -40, 0), (0, 40, 0))
    return solid(s.fuse(eye, tail).cut(k_).clean())


def pinion():
    pts = []
    a = 360 / Z_PIN
    for i in range(Z_PIN):
        for da, r in ((-.367 * a, R_PIN - 1.9), (-.122 * a, R_PIN + 1.5), (.122 * a, R_PIN + 1.5), (.367 * a, R_PIN - 1.9)):
            pts.append((PIN[0] + r * math.cos(math.radians(a * i + da + 180)), PIN[1] + r * math.sin(math.radians(a * i + da + 180))))
    return extrude_xz(pts, *Y_TOOTH).fuse(cyl(10.0, (PIN[0], 5.0, PIN[1]), (PIN[0], 8.4, PIN[1])))


def lidar_bracket():
    s = fuse(box(-40.3, 35, -32.5, 32.5, Z_LID, Z_LID + 3), box(-40.3, -37.3, -27.5, 27.5, 221.5, Z_LID + 3))
    return solid(s.cut(box(-14, 14, -10, 10, 250, 270)).clean())


def mast_cap():
    out = box(-42.5, 62.0, -YW, YW, 216, 300).intersect(clear_top(1.0))
    inn = box(-40.6, 60.0, -YW + 2, YW - 2, 200, 300).intersect(clear_top(3.2))
    s = out.cut(inn, box(-43, 35.8, -40, 40, 200, Z_LID + 3.0), box(35, 63, -12, 12, 200, 221))
    for x in (-37.0, 32.5):                                           # rails on the bracket
        s = s.fuse(box(x - 2.4, x + 2.4, -31.5, 31.5, Z_LID + 3.0, 290).intersect(clear_top(2.0)))
    return solid(s.clean())


def mast(k):
    x, z = PIN
    k.add("mast_box", mast_box(), rho="al")
    for t, sg in (("F", 1), ("R", -1)):
        for i in (0, 1):
            k.link(f"mast_pin_{t}{i}", "mast_box", "8 H7 reamed through wall and lug together, after the eight screws of the box are tight")
            k.add(f"lug_pad_{t}{i}", lug_pads()[2 * (sg < 0) + i], key="lug_pad", rho="al")
            k.link(f"lug_pad_{t}{i}", "mast_box", "structural epoxy")
            k.link(f"lug_pad_{t}{i}", f"mast_pin_{t}{i}", "round it")
        for i, (a, b) in enumerate(((1, 1), (-1, 1), (1, -1), (-1, -1))):
            k.screw(f"mast_screw_{t}{i}", 4, (sg * XB[1], a * MAST_AT[0], b * MAST_AT[1]), (-sg, 0, 0), ["mast_box", f"lug_pad_{t}{i // 2}", "drive_ring"], head="BHCS", grade="8.8", max_engage=8.0, L=12, step="B8 mast and bays", tool_len=60)
    k.add("guide_block", guide_block(), render="nylon", rho="pa12")
    for m in (1, -1):
        s = "LR"[m < 0]
        for i, z0 in enumerate((GUIDE[0], GUIDE[1] - 10)):
            k.add(f"bushing_{s}{i}", tube(5.03, 6.0, (X_ROD, m * Y_ROD, z0), (X_ROD, m * Y_ROD, z0 + 10)), key="bushing", render="nylon_light", mass=0.0005, kind="cots")
            k.link(f"bushing_{s}{i}", "guide_block", "press fit")
            k.link(f"bushing_{s}{i}", f"rod_{s}", "slides in it")
        r = cyl(5.0, (X_ROD, m * Y_ROD, Z_ROD[0]), (X_ROD, m * Y_ROD, Z_ROD[1])).cut(*[box(*q, -40, 40, 221.2, 260) for q in ((-60, X_ROD - 4.2), (X_ROD + 4.2, 0))])
        k.add(f"rod_{s}", r, key="rod", body="mast", render="alu", rho="al7075")
        k.link(f"rod_{s}", "rack", "eye" if m > 0 else "tail")
        for i, zz in enumerate((230.0, 250.0)):
            k.screw(f"rod_screw_{s}{i}", 4, (X_ROD - 4.2, m * Y_ROD, zz), (1, 0, 0), [f"rod_{s}", "lidar_bracket"], end="pem", head="BHCS", L=14, step="M mast on the bench", tool_len=60)
        k.screw(f"tail_screw_{s}", 4, (X_ROD, m * Y_ROD, 50.0), (0, 0, 1), ["rack", f"rod_{s}"], head="BHCS", L=16, step="M mast on the bench", tool_len=60)
    pads, spring = rod_pads()
    for m, q in zip((1, -1), pads):
        s = "LR"[m < 0]
        k.add(f"rod_pad_{s}", q, key="rod_pad", render="nylon_light", rho="pom")
        k.link(f"rod_pad_{s}", f"rod_{s}", "pressed on it by the spring")
        k.link(f"rod_pad_{s}", "guide_block", "slides in it")
        k.link(f"rod_pad_{s}", "pad_spring", "in its bore")
    k.add("pad_spring", spring, render="steel", mass=0.0008, kind="cots")
    for i in range(4):
        k.screw(f"guide_screw_s{i}", 3, (GUIDE_SIDE[0], (1, -1)[i % 2] * YW, GUIDE_SIDE[1 + i // 2]), (0, (-1, 1)[i % 2], 0), ["mast_box", "guide_block"], end="insert", head="FHCS", L=8, step="M mast on the bench", tool_len=60)
    for i, (y, zz) in enumerate(GUIDE_AT):
        k.screw(f"guide_screw{i}", 4, (-XB[1], y, zz), (1, 0, 0), ["mast_box", "guide_block"], end="insert", head="BHCS", L=8, step="M mast on the bench", tool_len=60)
    # ---- servo, rack, pinion
    k.add("servo", box(-23.2, 22.0, -30.5, 1.2, z - 12.35, z + 12.35).fuse(cyl(10.0, (x, 1.0, z), (x, 4.8, z))), render="motor_black", mass=0.0745, kind="cots")
    k.link("servo", "guide_block", "in its cradle")
    k.add("servo_clip", box(-34.0, 30.5, -24, -12, z + 12.45, z + 16.4), render="nylon", rho="pa12")
    for i, xx in enumerate((-29.6, 26.4)):
        k.screw(f"clip_screw{i}", 3, (xx, -18, z + 16.4), (0, 0, -1), ["servo_clip", "guide_block"], end="insert", head="FHCS", step="M mast on the bench", tool_len=60)
    k.add("pinion", pinion(), render="nylon_light", rho="pom")
    k.link("pinion", "servo", "screwed to the horn")
    k.link("pinion", "rack", "teeth")
    k.add("rack", rack(), body="mast", render="nylon", rho="pa12")
    for m in (1, -1):                                               # in a hard landing the lowered mast pushes with 300 N: into the ring, not into teeth and servo. Hard, not rubber: they must give less than the play in the teeth
        k.add(f"mast_stop_{'LR'[m < 0]}", solid(max(box(-48.0, -38.5, *sorted((m * 5.0, m * 13.0)), 36, 54).cut(rack(), drive_ring()).Solids(), key=lambda q: q.Center().z)), key="mast_stop", body="mast", render="nylon_light", rho="pom")
        k.link(f"mast_stop_{'LR'[m < 0]}", "rack", "bonded")
        k.link(f"mast_stop_{'LR'[m < 0]}", "drive_ring", "the lowered mast rests on it")
    # ---- LiDAR, hanging
    f = box(-32.5, 32.5, -32.5, 32.5, 220.5, Z_LID).fuse(cyl(26.0, (0, 0, 207), (0, 0, 221)))
    f = f.fuse(sphere(28.0, (0, 0, 228)).intersect(box(-40, 40, -40, 40, 200, 221)), cyl(6.0, (32.0, 0, 245.7), (40.5, 0, 245.7)))
    k.add("lidar", solid(f.clean()), body="mast", render="lidar_white", mass=0.265, kind="cots")
    k.add("lidar_plug", box(40.5, 57.5, -8, 8, 222, 253), body="mast", render="nylon", mass=0.03, kind="cots")
    k.link("lidar_plug", "lidar", "M12 plug")
    k.add("lidar_bracket", lidar_bracket(), body="mast", rho="al")
    for i, (a, b) in enumerate(((24, 18), (24, -18), (-24, 18), (-24, -18))):
        k.screw(f"lidar_screw{i}", 3, (a, b, Z_LID + 3), (0, 0, -1), ["lidar_bracket", "lidar"], max_engage=6.0, L=8, head="BHCS", step="M mast on the bench", tool_len=60)
    k.add("mast_cap", mast_cap(), body="mast", render="nylon", rho="pa12")
    k.link("mast_cap", "lidar_bracket", "two strips of foam tape")
    for t, sg in (("F", 1), ("R", -1)):
        for i, (y, zz) in enumerate(BAY_AT):
            k.screw(f"bay_screw_{t}{i}", 4, (sg * 69.5, sg * y, zz), (-sg, 0, 0), [f"bay_{t}", "mast_box"], end="pem", head="BHCS", L=8, tool_len=100, step="B8 mast and bays")


# ------------------------------------------------------------------------------------------------ centre bays before and behind the mast
BAY = (66.0, 133.0)
Z_BAY = -80.0
RIM = ((66.0, 200.4), (133.0, 118.0))
_u = Vector(RIM[1][0] - RIM[0][0], 0, RIM[1][1] - RIM[0][1]).normalized()
_n = Vector(-_u.z, 0, _u.x)            # out of the console
at = lambda s, h=0.0: Vector(RIM[0][0], 0, RIM[0][1]) + _u * s + _n * h
LID_SCREWS = (4.6, 98.0)               # distance along the rim
S_ESTOP, S_SOCK, Y_USB = 44.5, 78.0, 23.5
SPEC.update({
    "bay": dict(PRINT, price=58.0, qty_note="the front one with walls of 1.3 mm and two openings for the harness, the rear one for cargo: 1.6 mm"),
    "console_lid": dict(material="PA12", process="MJF print, 3 mm", finish="dyed black", price=16.0), "bay_lid": dict(PRINT, price=24.0),
    "estop": dict(pn="IDEC XA1E-BV3U02R (16 mm hole, 29 mm mushroom, 2 NC, IP65)", supplier="Mouser / RS", price=24.0, verified=True, source="IDEC catalogue XA series: button 29, 28 above the panel, 27.8 behind it"),
    "out_power": dict(pn="Neutrik NL4MP (48 V fused 10 A, 24 V)", supplier="Thomann / Mouser", price=2.5, verified=True, source="Neutrik drawing: D-size flange 26 x 31, 24 hole, 30 A"),
    "usb_port": dict(pn="USB-C panel extension, two screws, 28 x 10 flange, with rubber cap (recovery of the computer)", supplier="cable dealers", price=9.0, verified=False, source="usual size"),
    "out_eth": dict(pn="Neutrik NE8FDP RJ45 feed-through", supplier="Thomann / Mouser", price=9.5, verified=True, source="Neutrik drawing: D-size flange 26 x 31, 24 hole, 30.5 deep"),
})


def bay_profile(o=0.0):
    x0, x1 = BAY[0] + o, BAY[1] - o
    r = 65.0 + o
    lim = lambda z: min(x1, S.PIVOT_X - math.sqrt(max(r * r - z * z, 0)) if abs(z) < r else x1)
    zs = [Z_BAY + o] + [-r + 2 * r * i / 24 for i in range(25)] if S.PIVOT_X - r < x1 else [Z_BAY + o]
    return [(x0, Z_BAY + o)] + [(lim(z), z) for z in zs if z >= Z_BAY + o]


T_BAY = 1.6                            # wall: 1 kg of cargo in the hardest landing (calc_modules.py)


def bay(front):
    t = 1.3 if front else T_BAY                                     # the front one holds the console, no cargo
    p = bay_profile() + [RIM[1], RIM[0]]
    q = bay_profile(t) + [(BAY[1] - t, 300), (BAY[0] + t, 300)]
    s = extrude_xz(p, -YW, YW).cut(extrude_xz(q, -YW + t, YW - t))
    for y, z in BAY_AT:
        s = s.fuse(cyl(6.0, (BAY[0], y, z), (69.5, y, z)))
        s = s.cut(cyl(4.6, (110, y, z), (140, y, z)))                # for the key; behind the belt panel
    for d in LID_SCREWS:
        c = at(d)
        s = s.fuse(cyl(4.4, c - _n * 10, c).fuse(cyl(4.4, c - _n * 10 + _u * (-6 if d < 50 else 6), c + _u * (-6 if d < 50 else 6))).intersect(extrude_xz(p, -YW, YW)))
    s = s.cut(*[cyl(4.4, (BAY[0] - 1, y, z), (BAY[0] + t + 1, y, z)) for y, z in GUIDE_AT if z < 200])        # heads of the mast's screws
    s = s.cut(*[cyl(4.4, (BAY[0] - 1, a * MAST_AT[0], b * MAST_AT[1]), (BAY[0] + t + 1, a * MAST_AT[0], b * MAST_AT[1])) for a in (1, -1) for b in (1, -1)])
    if front:
        s = s.cut(box(120, 140, -5, 9, -78.4, -66), box(60, 70, 18, 30, 146, 172))
    return solid(s.clean())


def lid_plate(h):
    a, b = at(0.4), at((Vector(*[RIM[1][0], 0, RIM[1][1]]) - Vector(RIM[0][0], 0, RIM[0][1])).Length - .4)
    c, d = b + _n * h, a + _n * h
    return extrude_xz([(v.x, v.z) for v in (a, b, c, d)], -YW, YW)


def bay_lid():
    """Curved lid of the payload bay: up to what the arms leave, on a rim that drops into the bay."""
    tip = (S.PIVOT_X * -1 + S.ARM_L * math.cos(math.radians(180 - S.STOW_DEG)), S.ARM_L * math.sin(math.radians(180 - S.STOW_DEG)))
    def body(o, grow):
        a, b = at(0.4 + o), at(103.0 - o)
        s = extrude_xz([(a.x, a.z), (b.x, b.z), (b.x, 300), (a.x, 300)], -YW + o, YW - o).intersect(clear_top(grow))
        return s.cut(cyl(S.TIP_R + 9.5 + o, (tip[0], -80, tip[1]), (tip[0], 80, tip[1])))
    s = body(0, 1.0).cut(body(1.4, 2.6))
    a, b = at(3.0), at(100.4)
    rim = [(v.x, v.z) for v in (a + _n * 2, b + _n * 2, b - _n * 6, a - _n * 6)]
    a, b = at(4.6), at(98.8)
    inn = [(v.x, v.z) for v in (a + _n * 9, b + _n * 9, b - _n * 9, a - _n * 9)]
    s = s.fuse(extrude_xz(rim, -YW + T_BAY + .6, YW - T_BAY - .6).intersect(box(BAY[0] + T_BAY + .6, BAY[1] - T_BAY - .6, -YW, YW, 0, 300)).cut(extrude_xz(inn, -YW + T_BAY + 2.2, YW - T_BAY - 2.2)))
    for d in LID_SCREWS:
        c = at(d)
        s = s.cut(cyl(5.6, c - _n * 12, c - _n * .01).fuse(box(c.x - 7, c.x + 7, -5.6, 5.6, c.z - 14, c.z + 14).intersect(lid_plate(-12))))
    for y, z in GUIDE_AT:                                           # open downwards: it lifts off over the heads
        if z > 200:
            s = s.cut(cyl(4.4, (BAY[0] - 1, y, z), (BAY[0] + 2.6, y, z)), box(BAY[0] - 1, BAY[0] + 2.6, y - 4.4, y + 4.4, z - 30, z))
    return solid(max(s.Solids(), key=lambda q: q.Volume()).clean())


def bays(k):
    k.add("bay_F", bay(True), key="bay", render="nylon", rho="pa12")
    k.add("bay_R", c2(bay(False)), key="bay", render="nylon", rho="pa12")
    c = at(S_ESTOP)
    s = lid_plate(3.0).cut(cyl(8.1, c - _n * 5, c + _n * 9))
    for y in (13.4, -13.4):
        q = at(S_SOCK) + Vector(0, y, 0)
        s = s.cut(cyl(12.0, q - _n * 5, q + _n * 9))
    u = at(S_ESTOP) + Vector(0, Y_USB, 0)
    s = s.cut(place(box(-6.5, 6.5, -4.5, 4.5, -5, 9), u, _n, _u))
    k.add("console_lid", solid(s.clean()), render="nylon", rho="pa12")
    for i, d in enumerate(LID_SCREWS):
        k.screw(f"console_screw{i}", 3, (at(d, 3.0)).toTuple(), (_n * -1).toTuple(), ["console_lid", "bay_F"], end="insert", head="BHCS", L=8, step="B8 mast and bays", tool_len=60)
    e = cyl(14.5, c + _n * 14, c + _n * 28).fuse(cyl(10.5, c + _n * 3, c + _n * 14.1), cyl(8.0, c - _n * 27.8, c + _n * 3.1))
    k.add("estop", solid(e.clean()), render="red", mass=0.020, kind="cots")
    k.add("estop_nut", solid(cyl(10.0, c - _n * 6, c).cut(cyl(8.0, c - _n * 7, c + _n))), render="nylon", mass=0.002, kind="cots", part_of="estop", pn="ring nut of the button", price=0.001, verified=True)
    k.link("estop_nut", "estop", "thread")
    k.link("estop_nut", "console_lid", "clamps the button on the lid")
    for n, y in (("out_power", 13.4), ("out_eth", -13.4)):
        q = at(S_SOCK) + Vector(0, y, 0)
        s = place(box(-15.5, 15.5, -13, 13, 0, 2.0), q + _n * 3, _n, _u).fuse(cyl(11.7, q - _n * 27.5, q + _n * 5.5)).cut(cyl(9.0, q - _n * 2, q + _n * 9))
        k.add(n, solid(s.clean()), render="nylon", mass=0.032, kind="cots")
        k.link(n, "console_lid", "two M3 thread-forming screws of the socket")
    k.add("usb_port", solid(place(box(-14.5, 14.5, -5, 5, 0, 1.6), u + _n * 3, _n, _u).fuse(place(box(-6, 6, -4, 4, -20, 1), u + _n * 3, _n, _u)).cut(place(box(-4.5, 4.5, -1.7, 1.7, -4, 3), u + _n * 3, _n, _u))), render="nylon", mass=0.008, kind="cots")
    k.link("usb_port", "console_lid", "two M2.5 screws of the port")
    k.add("bay_lid", c2(bay_lid()), render="nylon", rho="pa12")
    k.add("cargo_label_bay", c2(box(78, 108, -18, 18, 150, 300).intersect(clear_top(2.6)).cut(clear_top(2.7))), key="cargo_label", render="nylon_light", mass=0.0003, kind="consumable")        # under the lid
    k.link("bay_lid", "bay_R", "hook and spring latch, opens by hand")


# ------------------------------------------------------------------------------------------------ belt panels: front and rear face of the ball, with camera, lights, speaker
A_PAN = (-17.6, 34.0)                  # polar; below it follows the face of the drawer
Y_PAN = (-55.6, 33.0)                 # 4.4 mm to the plate: there the printed rim goes when the wheel's edge pushes it aside
PAN_SCREWS = ((-14.0, 238.0, False), (15.0, 235.0, True), (30.0, 235.0, True))  # angle, radius, head on a full-height arch land
CAM_G, CAM_TILT = (268.9, -25.0), 20.0  # middle of the camera's glass (x, z; y 0), degrees below the horizontal. It stands upright, colour lens at the bottom: 58 deg wide, 87 deg high.
                                       # From there it sees the ground 60 mm in front of the belt, 283 mm away (it measures from 280 on), and 2 mm stay to the arm actuator
CAM = (-CAM_TILT, CAM_G[0] * math.cos(math.radians(CAM_TILT)) - CAM_G[1] * math.sin(math.radians(CAM_TILT)) - 25.05, 0.0)      # polar angle of its axis, back (along the axis), y
H_CAM = CAM_G[0] * math.sin(math.radians(CAM_TILT)) + CAM_G[1] * math.cos(math.radians(CAM_TILT))      # its middle beside that ray
CAM_WIN, Y_WIN = (-16.6, 4.0), 15.0    # clear opening in the belt: polar, half width; the view leaves it between -16.3 and 1.7 deg
R_WIN = 285.9                          # ledge under the window: 1.0 mm to the camera's glass, the skin gives way there when the robot tumbles on it
DATA = 1.9e-6                          # kg/mm3 of a data cable: USB 3 with 4.5 mm has 30 g/m
HOLE_ANT = (208.0, 84.0)               # leads of the antennas through the side wall (x, z)
BAR_Y, BAR_A = (-21.0, 21.0), (8.5, 28.5)
SOCK_A = 20.5
SPK = (27.0, 94.0)                     # speaker in the inner wall: x from the pivot, z
BED_U, BED_H = (1.0, 23.0), (.5, 43.5)  # two strips on each lateral face of the camera
BED_T = .25
WINDOW_JAMB = (-17.55, 18.70)         # back the ledge beyond the +/-16.7 rebate, leave room for the rear antennas
SPEC.update({
    "camera_bed": dict(pn="Camera lateral pad, 22 x 43 x 0.25 mm", material="two-part silicone compatible with PA12 and camera finish",
                       process="Cast on the bench, mask glass and port. Lot test and cut wire per BELT.md", price=.35, verified=False),
    "belt_panel": dict(PRINT, price=92.0, qty_note="front and rear equal; skin, trough for the stowed tip wheels and camera pocket in one print"),
    "camera": dict(pn="Intel RealSense D435i", supplier="RealSense / Mouser", price=334.0, verified=True, source="data sheet: 90 x 25 x 25.05 mm, 75 g, 2 x M3 on 45 mm in the back, 3 mm deep, USB-C"),
    "camera_front": dict(pn="(front glass of the camera, same product)", price=0.0, supplier="-"),
    "cam_window": dict(material="clear polycarbonate 1.0 mm, hard coated, formed to the belt's radius", process="routed, bent warm", finish="foam ring around the projector against reflections", price=6.0),
    "cam_plug": dict(pn="USB-C 3.1 angled plug of the camera's cable", supplier="cable dealers", price=9.0, verified=False, source="usual size"),
    "lte_ant": dict(pn="flexible LTE antenna 80 x 15, SMA lead", supplier="Mouser", price=8.0, verified=False, source="usual size of the class"),
    "wifi_ant": dict(pn="Molex 146153 flex antenna, U.FL", supplier="Mouser", price=3.5, verified=False, source="usual size"),
    "light_lens": dict(material="opal polycarbonate rod 8 mm, one side milled flat", process="cut 88 mm, bond", finish="none", price=3.0, qty_note="4 pieces"),
    "light_pcb": dict(pn="aluminium LED strip 12 V, 8 mm wide, 80 mm, 3 W (front warm white, rear red)", supplier="LED dealers", price=4.0, verified=False, source="usual size of the class"),
    "speaker": dict(pn="Visaton K 50 WP 8 Ohm (2915)", supplier="Mouser / RS 431-8484", price=9.0, verified=True, source="Visaton data sheet: 50 mm, cut-out 46, 48 g, IP65 from the front; depth 18.5 (RS)"),
    "power_button": dict(pn="16 mm illuminated button IP65 on a blank D plate (Neutrik DBA)", supplier="Mouser / Thomann", price=11.0, verified=False, source="usual sizes"),
    "charge_socket": dict(pn="Neutrik NL4MP (charger 53.3 V 10 A, and 48 V out)", supplier="Thomann / Mouser", price=2.5, verified=True, source="Neutrik drawing: D-size flange 26 x 31, 24 hole, 30 A"),
})


def stowed_tip():
    """Axle of the rear arm's tip wheels when it is folded: over the front of the body."""
    a = math.radians(180 - S.STOW_DEG)
    return -S.PIVOT_X + S.ARM_L * math.cos(a), S.ARM_L * math.sin(a)


def tangent(p, c, r, sgn):
    """Point where the tangent from p touches the circle c, r."""
    d = math.hypot(p[0] - c[0], p[1] - c[1])
    b = math.atan2(p[1] - c[1], p[0] - c[0]) + sgn * math.acos(r / d)
    return b, (c[0] + r * math.cos(b), c[1] + r * math.sin(b))


def trough(o=0.0):
    """Line from the bay under the tip wheels to the top of the panel (x, z); o further down."""
    c, r = stowed_tip(), S.TIP_R + 9.5 + o                         # the tip goes 7 deeper when the arm runs into its rubber stop
    p0, p1 = (BAY[1] + 1.5 + o * .4, RIM[1][1] - 1.5 - o), (pxz(S.BELT_R, A_PAN[1])[0], pxz(S.BELT_R, A_PAN[1])[1] - o)
    b0, _ = tangent(p0, c, r, 1)
    b1, _ = tangent(p1, c, r, -1)
    b0, b1 = [b if b < 0 else b - 2 * math.pi for b in (b0, b1)]
    return [p0] + [(c[0] + r * math.cos(b0 + (b1 - b0) * i / 20), c[1] + r * math.sin(b0 + (b1 - b0) * i / 20)) for i in range(21)] + [p1]


def panel_room(o=0.0):
    """Outline of the panel box (x, z): trough, skin, around the arm actuator; o inward."""
    r = 64.0 + o
    skin = arc(S.BELT_R - o, A_PAN[1] - math.degrees(o / 287), A_PAN[0] + math.degrees(o / 287), 40)
    pts = trough(o) + skin[1:]
    s = extrude_xz(pts + [(S.PIVOT_X + 30, skin[-1][1]), (S.PIVOT_X, skin[-1][1]), (BAY[1] + 1.5 + o * .4, 40)], 0, 1)
    return solid(s.cut(cyl(r, (S.PIVOT_X, -5, 0), (S.PIVOT_X, 5, 0)), box(0, S.PIVOT_X, -5, 5, -200, 66 + o)).clean())


def slab(s, y0, y1):
    """Unit prism (y 0 ... 1) to y0 ... y1."""
    return max(prism(s, y0, y1).Solids(), key=lambda q: q.Volume())


def cam_box(g=0.0, r0=None, r1=None, dy=0.0, h=90.0):
    a, r, y = CAM
    r0, r1 = r0 or r, r1 or r + 25.05
    return rot_y(box(r0 - g, r1 + g, y - 12.5 - g - dy, y + 12.5 + g + dy, H_CAM - h / 2 - g, H_CAM + h / 2 + g), -a)


def cam_view(o=0.0):
    """Outline (x, z) of the free space from the camera's glass to the belt, o outward."""
    a, r, _ = CAM
    q = lambda u, h: (u * math.cos(math.radians(a)) - h * math.sin(math.radians(a)), u * math.sin(math.radians(a)) + h * math.cos(math.radians(a)))
    return shapely.Polygon([q(r + 24.5, H_CAM - 45.25), q(r + 24.5, H_CAM + 45.25), *[pxz(q_, CAM_WIN[i]) for i, q_ in ((1, S.BELT_R), (1, 300), (0, 300), (0, S.BELT_R))]]).buffer(o, join_style="mitre")


R_BACK, Y_BACK = 250.0, -48.7         # from this radius on belt panels and drawer faces end there: in the worst landing the printed rim comes in to |y| 54.3 at r 257 and 50.3 at r 284 (wheel module, calc_room.py), and 1.5 stay free there

def behind_rim(o=0.0):
    return tube(R_BACK - o, 300, (0, -70, 0), (0, Y_BACK + o, 0))


def edge_lip(a0, a1):
    """Printed on the edge of a panel, 0.6 mm thick and at 45 deg: closes the seam to the eye and to dust. The rim folds it down to the step when it comes in, with some 10 N and 2 % of strain."""
    (r, y), e, t = (285.6, Y_BACK), Y_BACK + 58.2, .6 * math.sqrt(2)
    return revolve_y([(r, y + .5), (r, y), (r - e, y - e), (r - e - t, y - e), (r - t, y), (r - t, y + .5)]).intersect(sector(200, 300, a0, a1, -70, 0, 24))


def belt_panel():
    y0, y1 = Y_PAN
    t = 1.6
    s = slab(panel_room(), y0, y1).cut(behind_rim(), slab(panel_room(t), y0 + t, y1 - t).cut(behind_rim(t)))

    s = s.cut(box(0, BAY[1] + 6, y0 - 1, y1 + 1, -200, 100), box(0, S.PIVOT_X + 48, y0 + t, y1 - t, -200, 66 + t + 2), cyl(66.0, (S.PIVOT_X, y0 + t, 0), (S.PIVOT_X, y1 - t, 0)))       # open toward the actuator
    a, r, y = CAM                                                   # the camera goes in from outside, through the opening of its window; two bridges behind it, open between them
    lo = lambda r0, r1, h0, h1: rot_y(box(r0, r1, -40, 40, H_CAM + h0, H_CAM + h1), -a)
    pocket = cam_box(2.2).cut(cam_box(.25, r, 300), lo(200, r + 1, -18, 18), lo(200, r + .3, 30, 60), lo(200, r + .3, -60, -30), rot_y(box(r - 8, r + 22, -8, 8, H_CAM - 60, H_CAM - 44), -a))
    s = s.cut(sector(R_WIN, 300, CAM_WIN[0] - .37, CAM_WIN[1] + .37, -Y_WIN - 1.7, Y_WIN + 1.7, 12))
    s = s.fuse(pocket.intersect(cyl(R_WIN, (0, -70, 0), (0, 70, 0))), flat(cam_view(1.6), *WINDOW_JAMB).intersect(cyl(R_WIN, (0, -70, 0), (0, 70, 0))))
    s = s.cut(flat(cam_view(), -Y_WIN, Y_WIN), cam_box(.25, r, r + 25), cyl(62.6, (S.PIVOT_X, -40, 0), (S.PIVOT_X, 34, 0)))
    x, z = HOLE_ANT
    s = s.cut(cyl(3.3, (x, y0 - 1, z), (x, y0 + 3, z)))
    for d, r, _ in PAN_SCREWS:
        x, z = pxz(r, d)
        s = s.fuse(cyl(6.2, (x, -YP + .1, z), (x, y0 + 6.5, z)).fuse(rot_y(box(r, 280, y0, Y_BACK + 6.0, -1.0, 1.0), -d).cut(behind_rim())).intersect(cyl(285, (0, -70, 0), (0, 70, 0))))
    m = sum(BAR_A) / 2
    L = math.radians(BAR_A[1] - BAR_A[0]) * 283
    for yb in BAR_Y:
        s = s.fuse(rot_y(box(271.5, 284.5, yb - 6.2, yb + 6.2, -L / 2 - 2, L / 2 + 2), -m).intersect(cyl(286, (0, -70, 0), (0, 70, 0))))
        s = s.cut(rot_y(box(273.5, 300, yb - 4.2, yb + 4.2, -L / 2, L / 2), -m), rot_y(box(270, 274, yb - 2, yb + 2, L / 2 - 8, L / 2 - 3), -m))
    s = s.fuse(rot_y(box(278.5, 285.0, -14.5, 14.5, -17, 17), -SOCK_A).intersect(cyl(286, (0, -70, 0), (0, 70, 0))))
    s = s.cut(rot_y(box(282.5, 300, -13.2, 13.2, -15.7, 15.7), -SOCK_A), cyl(12.1, Vector(*[pxz(240, SOCK_A)[0], 0, pxz(240, SOCK_A)[1]]), Vector(pxz(300, SOCK_A)[0], 0, pxz(300, SOCK_A)[1])))
    x, z = S.PIVOT_X + SPK[0], SPK[1]
    s = s.fuse(cyl(27.5, (x, y1 - 4.5, z), (x, y1, z)).intersect(slab(panel_room(), y0, y1)))
    s = s.cut(cyl(25.3, (x, y1 - 1.6, z), (x, y1 + 1, z)), cyl(23.0, (x, y1 - 10, z), (x, y1 + 1, z)))
    s = s.fuse(edge_lip(A_PAN[0] + .3, A_PAN[1] - .3))
    shell = solid(max(s.clean().Solids(), key=lambda q: q.Volume()))
    return solid(shell.fuse(I.belt_sector(1, False)).clean())


def camera_beds():
    """Four pads inside the existing pocket. No glue on the glass."""
    a, r, _ = CAM
    for side in (-1, 1):
        for end in (-1, 1):
            y = sorted((side*12.5, side*(12.5+BED_T)))
            h = sorted(H_CAM + end*d for d in BED_H)
            yield rot_y(box(r+BED_U[0], r+BED_U[1], *y, *h), -a)


def belts(k):
    k.both("belt_panel", belt_panel(), render="nylon", rho="pa12")
    a, r, y = CAM
    for i, (d, rs, on_arch) in enumerate(PAN_SCREWS):
        x, z = pxz(rs, d)
        k.both(f"panel_bush{i}", cyl(R_BUSH, (x, -(YO if d > 20 else YP + T_WEB + .1), z), (x, -YP + .1, z)), key="panel_bush", render="alu", rho="al")
        k.link2(f"panel_bush{i}_{{s}}", "plate_{R}", "bonded with a drop of acrylic, so that it stays when the panel leaves")
        k.screw2(f"panel_screw_{{s}}{i}", 4, (x, -YO - (H_ARCH if on_arch else 0), z), (0, 1, 0), ["plate_{R}", f"panel_bush{i}_{{s}}", "belt_panel_{s}"], end="insert", head="BHCS" if on_arch else "FHCS", grade="8.8", step="B10 belt panels", tool_len=60)
    for i, shape in enumerate(camera_beds()):
        k.both(f"camera_bed{i}", shape, key="camera_bed", render="rubber", kind="consumable", mass=shape.Volume()*I.BELT_RHO)
        for part in ("camera", "belt_panel"):
            k.link2(f"camera_bed{i}_{{s}}", part+"_{s}", "silicone bonded in place, cut out on the bench. Renew per BELT.md")
    k.both("camera", cam_box(0, r, r + 24.0), render="alu", mass=0.074, kind="cots")
    k.both("camera_front", cam_box(0, r + 24.0, r + 25.05), render="glass", mass=0.001, kind="consumable")
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    for i, h in enumerate((H_CAM + 22.5, H_CAM - 22.5)):
        rr = r - 2.2
        k.screw2(f"camera_screw_{{s}}{i}", 3, (rr * ca - h * sa, y, rr * sa + h * ca), (ca, 0, sa), ["belt_panel_{s}", "camera_{s}"], head="FHCS", max_engage=3.0, L=5, step="N belt panel on the bench", tool_len=60)
    k.both("cam_window", sector(R_WIN + .05, S.BELT_R, CAM_WIN[0] - .33, CAM_WIN[1] + .33, -Y_WIN - 1.6, Y_WIN + 1.6, 12), render="polycarb", rho="pc")
    k.link2("cam_window_{s}", "belt_panel_{s}", "bonded with neutral silicone, cut out to change the camera")
    k.both("cam_plug", rot_y(box(r + 5, r + 20, -4, 4, H_CAM - 55, H_CAM - 45.05), -a), key="cam_plug", render="nylon", mass=0.004, kind="cots")
    k.link2("cam_plug_{s}", "camera_{s}", "USB-C, plugged")
    m = sum(BAR_A) / 2
    L = math.radians(BAR_A[1] - BAR_A[0]) * 283
    for t, f in (("F", lambda q: q), ("R", c2)):
        for i, yb in enumerate(BAR_Y):
            k.add(f"light_pcb_{t}{i}", f(rot_y(box(273.5, 275.5, yb - 4, yb + 4, -L / 2 + 1, L / 2 - 1), -m)), key="light_pcb", render="alu", mass=0.004, kind="cots")
            lens = rot_y(box(277.0, 300, yb - 4.1, yb + 4.1, -L / 2 + .1, L / 2 - .1), -m).intersect(cyl(S.BELT_R - .2, (0, -70, 0), (0, 70, 0)))
            k.add(f"light_lens_{t}{i}", f(lens), key="light_lens", render="led" if t == "F" else "red", rho="pc")
            k.link(f"light_pcb_{t}{i}", f"belt_panel_{t}", "thermal tape")
            k.link(f"light_lens_{t}{i}", f"belt_panel_{t}", "bonded")
        x, z = S.PIVOT_X + SPK[0], SPK[1]
        k.add(f"speaker_{t}", f(cyl(25.0, (x, 31.4, z), (x, 32.8, z)).fuse(cyl(22.7, (x, 26, z), (x, 32, z)), cyl(16.0, (x, 14.3, z), (x, 26.1, z)))), key="speaker", render="motor_black", mass=0.048, kind="cots")
        k.link(f"speaker_{t}", f"belt_panel_{t}", "bonded with silicone")
    d_plate = lambda: rot_y(box(282.5, 284.5, -13, 13, -15.5, 15.5), -SOCK_A)
    ray = lambda q: Vector(pxz(q, SOCK_A)[0], 0, pxz(q, SOCK_A)[1])
    k.add("charge_socket", c2(solid(d_plate().fuse(cyl(11.7, ray(257), ray(286))).cut(cyl(9.0, ray(275), ray(290))))), render="nylon", mass=0.032, kind="cots")
    k.add("power_button", solid(d_plate().fuse(cyl(9.0, ray(258), ray(283)), cyl(9.0, ray(284), ray(286.5)))), render="alu", mass=0.03, kind="cots")
    # antennas on the inside of the rear skin, next to the computer's bowl: they never move
    for n, key, a0, a1, y0, y1, m in (("lte_ant", "lte_ant", -14.0, 2.0, -46.0, -31.0, .003), ("wifi_ant0", "wifi_ant", -14.0, -7.0, -30.0, -18.0, .001), ("wifi_ant1", "wifi_ant", -4.0, 3.0, -30.0, -18.0, .001)):
        k.add(n, c2(sector(284.7, 285.3, a0, a1, y0, y1, 8)), key=key, render="brass", mass=m, kind="cots")
        k.link(n, "belt_panel_R", "self-adhesive")
    k.link("charge_socket", "belt_panel_R", "two thread-forming screws of the socket")
    k.link("power_button", "belt_panel_F", "two thread-forming screws of the plate")


# ------------------------------------------------------------------------------------------------ cables with their real radii; battery connectors
R_SBS, T_SBS = 161.0, -70.4            # pair of battery connectors behind the pack's end, on its side: axis parallel to the mouths of the terminals, middle of the pair
Y_C = TF + 20.3                        # its middle: the two wires lie one above the other, and the plug passes over the screw heads of the arm actuator (to y 69)
ACT_HEADS = ((-146.6, 36.5), (-162.1, -47.8), (-194.6, -52.1))      # the ones beside it
CRADLE_SCREWS = ((157.0, 0.0), (146.5, -104.0))
LEAD_OUT = (186.0, 221.1)              # where the leads leave the pack (r, deg), between the heads of its screws
SPEC.update({
    "lead": dict(material="silicone wire 10 AWG, 1050 x 0.08", process="cut, crimp", finish="red and black", price=2.5),
    "bundle": dict(material="wires as in wiring.py, braided PET sleeve", process="made on a board", finish="black", price=14.0),
    "eth_switch": dict(pn="BotBlox SwitchBlox (5 x 10/100, 45 x 45 mm)", supplier="BotBlox", price=75.0, verified=True, source="vendor listing: 44.5 mm square, 5-60 V, Molex PicoBlade; height 10 assumed"),
    "cable_clip": dict(PRINT, price=1.0), "grommet": dict(material="TPU 85A", process="print", finish="black", price=1.0),
})


def path(pts, R):
    """Wire along pts with bends of radius R (or a list, one per corner)."""
    P = [Vector(*p) for p in pts]
    R = R if isinstance(R, (list, tuple)) else [R] * (len(P) - 2)
    R = [*R]
    tl = [0.0] + [math.tan((P[i] - P[i - 1]).getAngle(P[i + 1] - P[i]) / 2) for i in range(1, len(P) - 1)] + [0.0]       # tangent length / radius
    for i in range(1, len(P)):                                      # two bends that do not fit on their segment: the larger one gives way
        u, v = (tl[i - 1] * R[i - 2] if i > 1 else 0.0), (tl[i] * R[i - 1] if i < len(P) - 1 else 0.0)
        o = u + v - (P[i] - P[i - 1]).Length + .01
        if o > 0 and u >= v:
            R[i - 2] = (u - o) / tl[i - 1]
        elif o > 0:
            R[i - 1] = (v - o) / tl[i]
    e, a = [], P[0]
    for i in range(1, len(P) - 1):
        u, v = (P[i - 1] - P[i]).normalized(), (P[i + 1] - P[i]).normalized()
        th = math.acos(max(-1.0, min(1.0, u.dot(v))))
        if math.pi - th < 1e-3:
            continue
        r = R[i - 1]
        d = r / math.tan(th / 2)
        q0, q1 = P[i] + u * d, P[i] + v * d
        m = P[i] + (u + v).normalized() * (r / math.sin(th / 2) - r)
        if (q0 - a).Length > 1e-3:
            e.append(cq.Edge.makeLine(a, q0))
        e.append(cq.Edge.makeThreePointArc(q0, m, q1))
        a = q1
    if (P[-1] - a).Length > 1e-3:
        e.append(cq.Edge.makeLine(a, P[-1]))
    return cq.Wire.assembleEdges(e)


def cable(pts, R, od):
    w = path(pts, R)
    d = (Vector(*pts[1]) - Vector(*pts[0])).normalized()
    return cq.Solid.sweep(cq.Wire.makeCircle(od / 2, Vector(*pts[0]), d), [], w, transitionMode="right")


def slot(pts, R, wd, y0, y1):
    """Channel for a path that lies in a plane y = const."""
    w = path(pts, R)
    p, d = Vector(*pts[0]), (Vector(*pts[1]) - Vector(*pts[0])).normalized()
    n = d.cross(Vector(0, 1, 0)) * (wd / 2)
    q = [Vector((p + n * s).x, y, (p + n * s).z) for s, y in ((1, y0), (-1, y0), (-1, y1), (1, y1))]
    return cq.Solid.sweep(cq.Wire.makePolygon([*q, q[0]]), [], w, transitionMode="right")


def _sbs(s, u=0.0):
    """Point of the connector pair: s along the pair toward the pack, u toward the axle."""
    x, z = rt(A_T, R_SBS - u, T_SBS - s)
    return -x, z


def sbs_box(s0, s1, w, y0, y1):
    return extrude_xz([_sbs(s0, w), _sbs(s1, w), _sbs(s1, -w), _sbs(s0, -w)], y0, y1)


def cradle():
    """Holds the pair of connectors; an arm between the two wires reaches the metal beyond the arm actuator."""
    q = lambda r, t: shapely.Point(rt(A_T, r, t))
    w = 8.25 + 1.65
    g = shapely.unary_union([shapely.MultiPoint([q(R_SBS + m * (w - 2), t) for m in (1, -1) for t in (-109.0, -31.0)]).convex_hull.buffer(2.0),
                             shapely.unary_union([q(CRADLE_SCREWS[0][0], CRADLE_SCREWS[0][1]).buffer(5.0), q(R_SBS + 5, -40).buffer(3), q(R_SBS - 7, -40).buffer(3)]).convex_hull,
                             shapely.unary_union([q(*CRADLE_SCREWS[1]).buffer(5.0), q(R_SBS - 6, -92).buffer(3), q(R_SBS - 6, -106).buffer(3)]).convex_hull]).buffer(1.5).buffer(-1.5)
    s = mirror_yz(flat(g, YO, TF))
    s = s.fuse(sbs_box(-39.5, 39.5, w, TF - .5, TF + 14).cut(sbs_box(-50, 50, 8.4, Y_C - 18.05, 200), sbs_box(-26, 26, 30, TF, 200)))
    s = s.fuse(*[cyl(4.2, (-x, YO, z), (-x, TF + 1, z)) for x, z in [rt(A_T, *c) for c in CRADLE_SCREWS]])
    return solid(s.cut(*[cyl(4.3, (x, YO - 1, z), (x, YO + 4.4, z)) for x, z in ACT_HEADS]).clean())


def lead_paths():
    """The two wires from the left pack to its connector: straight out of its end, one bend."""
    a, b = _sbs(42.4), _sbs(60.0)
    e, n = pxz(*LEAD_OUT), pxz(1, LEAD_OUT[1] - 90)
    c = cross(a, (b[0] - a[0], b[1] - a[1]), e, n)
    return [([(p[0], Y_C + h, p[1]) for p in (a, c, e)], [28.0]) for h in (-7.5, 7.5)]


def cross(p, u, q, v):
    """Intersection of two lines in the plane x-z (points as x, z)."""
    s = ((q[0] - p[0]) * v[1] - (q[1] - p[1]) * v[0]) / (u[0] * v[1] - u[1] * v[0])
    return p[0] + u[0] * s, p[1] + u[1] * s


def cables(k):
    y0, y1 = Y_C - 18.05, Y_C + 18.05
    b = sbs_box(-42.4, 13.5, 8.25, y0, y1).cut(sbs_box(-15.2, 14, 4.25, Y_C - 14, Y_C + 14))
    p = sbs_box(13.6, 42.4, 8.25, y0, y1).fuse(sbs_box(-13.4, 13.7, 4.05, Y_C - 13.8, Y_C + 13.8))
    k.both("sbs_body", solid(b), "LR", key="sbs", render="red", mass=0.055, kind="cots")
    k.both("sbs_pack", solid(p), "LR", key="sbs", render="red", mass=0.055, kind="cots")
    k.link2("sbs_pack_{s}", "sbs_body_{s}", "plugged", "LR")
    k.link2("sbs_pack_{s}", "pack_frame_{s}", "10 AWG leads through grommets", "LR")
    k.link2("sbs_body_{s}", "cradle_{s}", "snaps into its cradle", "LR")
    for i, (pts, R) in enumerate(lead_paths()):
        n = f"lead{i}"
        k.both(n, cable(pts, R, OD10), "LR", key="lead", render="orange", mass=0.004, kind="consumable")
        k.link2(n + "_{s}", "sbs_pack_{s}", "crimped", "LR")
        k.link2(n + "_{s}", "pack_frame_{s}", "through its wall", "LR")
    # ---- two equal harnesses from bowl to bowl, in front of the front bay and behind the rear one: front motor bus, minus, signals; rear battery bus, signals
    x, z = P_X
    xf, zf = BAY[1] + 13.0, -79.0                                  # below the lower stop of the front arm
    k.both("harness", cable([(x, 66.5, z), (x, 40, z), (118, 40, zf), (xf, 40, zf), (xf, -40, zf), (118, -40, zf), (x, -40, z), (x, -66.5, z)], 14.0, 12.0), key="bundle", render="nylon", mass=0.048, kind="consumable")
    g = tube(6.1, 9.9, (x, YP - 1.5, z), (x, YO + 1.4, z)).fuse(tube(6.1, 12.5, (x, YO, z), (x, YO + 1.4, z)))
    for n, h, s in (("LF", "F", solid(g)), ("RF", "F", solid(mirror_y(g)))):
        k.both(f"grommet_{n}", s, key="grommet", render="rubber", rho="tpu")
        for q, o in (("F", "F"), ("R", "R")):
            k.link(f"grommet_{n}_{q}", f"harness_{o}", "slit, around it")
    a, r, _ = CAM
    q = lambda u, h: Vector(u * math.cos(math.radians(a)) - (H_CAM + h) * math.sin(math.radians(a)), 0, u * math.sin(math.radians(a)) + (H_CAM + h) * math.cos(math.radians(a)))
    e, c = q(r + 5, -50), q(r - 9, -50)                             # USB 3 to the cameras: a branch in the middle of both harnesses
    k.both("cam_lead", cable([(xf, -12, zf), (196, -12, zf + 1), (c.x, 0, c.z), (e.x, 0, e.z)], [14.0, 10.0], 4.5), key="data_lead", render="nylon", mass=0.003, kind="consumable", price=1.0)
    k.link2("cam_lead_{s}", "harness_{s}", "branch")
    k.link2("cam_lead_{s}", "cam_plug_{s}", "moulded")
    k.add("imu_lead", cable([(18.1, 0, ZD[1] + 4.5), (38, 0, ZD[1] + 4.5), (52, 36.5, ZD[1] + 4.5), (56, 36.5, -62), (104, 36.5, -62), (118, 40, zf + 2)], [10.0, 10.0, 8.0, 8.0], 3.0), key="data_lead", render="nylon", mass=0.002, kind="consumable", price=2.0)
    k.link("imu_lead", "imu", "plugged")
    k.link("imu_lead", "harness_F", "branch")
    k.add("harness_bay", cable([(xf, 2, zf + 5), (102, 2, zf + 5), (102, 2, 112)], 20.0, 8.0), key="bundle", render="nylon", mass=0.022, kind="consumable")
    k.link("harness_bay", "harness_F", "branch")
    # LiDAR: loop between the moving plug and a clip on the wall of the mast box; it opens by 60 mm when the mast goes up
    xp, xc, yc, zb = 49.0, 6.0, 25.0, 64.5
    r = math.hypot(xp - xc, yc) / 2
    k.add("lidar_cable", cable([(xp, 0, 222.0), (xp, 0, zb), (xc, yc, zb), (xc, yc, 160.0), (79, yc, 160.0), (79, yc, 60.0)], [r - .01, r - .01, 15.0, 15.0], 6.0), key="bundle", render="nylon", mass=0.03, kind="consumable")
    k.link("lidar_cable", "lidar_plug", "one piece")
    k.add("cable_clip", box(xc - 7, xc + 7, yc - 5, YW - 2, 118, 126).cut(cyl(3.2, (xc, yc, 100), (xc, yc, 140)), box(xc - 2.4, xc + 2.4, 10, yc, 100, 140)), render="nylon", rho="pa12")
    k.link("cable_clip", "mast_box", "structural acrylic")
    k.add("eth_switch", box(68.2, 78.2, -22.5, 22.5, -20, 25), render="pcb", mass=0.015, kind="cots")
    k.link("eth_switch", "bay_F", "in clips on the wall")
    k.add("servo_if", box(73.4, 75.0, -21, 21, 29, 62), render="pcb", mass=0.005, kind="cots")                      # on the wall above it, a hand's breadth from the servo
    k.add("servo_if_p0", compound([box(75.0, 86.0, -18, -9, 31, 44), box(75.0, 82.0, 6, 20, 52, 59), cyl(4.5, (75.0, 12, 38), (79.0, 12, 38))]), render="nylon", mass=0.007, kind="cots", part_of="servo_if", pn="on the adapter", price=0.001, verified=True)
    k.link("servo_if", "bay_F", "on 7 mm clips on the wall, past the boss of the console's screw")
    k.link("servo_if_p0", "servo_if", "soldered")


GROUPS = [frame, packs, dial, seams, drawers, mast, bays, belts, cables]


def build():
    k = Kit()
    for g in GROUPS:
        g(k)
    return dict(parts=k.P, joints=k.J, links=k.L, cutouts=k.cut)


def _pack(s):
    own = [f"{n}_{s}" for n in ("pack_floor", "pack_frame", "pack_bond", "pack_insulation", "pack_window", "holder_in", "holder_out", "cells", "cell_ends", "strips_in", "strips_out", "bms", "pack_fuse", "pack_liner0", "pack_liner1", "pack_ring0", "pack_ring1")]
    return lambda n: n in own


def _comp(n):
    return n in ("comp_tray", "carrier", "heat_block", "j401", "orin_nx", "router", "plugs", "plugs_top", "ant_plugs", *GLANDS) or n.startswith(("j401_screw", "carrier_screw")) or n.split("_p")[0] in [q[0] for q in CAR_ITEMS]


def _drawer(t):
    own = [f"{n}_{t}" for n in ("drawer", "drawer_face", "latch", "latch_shaft", "latch_crank", "latch_case", "latch_cover", "latch_ball", "latch_bolt0", "latch_bolt1")]
    return lambda n: n in own or n.startswith((f"face_screw_{t}", f"latch_screw_{t}", f"knob_screw_{t}")) or n.startswith("drawer_runner") and n.endswith(f"_{t}")


def _mast(n):
    return n in ("mast_box", "guide_block", "rod_pad_L", "rod_pad_R", "pad_spring", "servo", "servo_clip", "pinion", "rack", "lidar", "lidar_plug", "lidar_bracket", "mast_cap", "cable_clip", "rod_L", "rod_R", "mast_stop_L", "mast_stop_R") or \
        n.startswith(("lug_pad_", "bushing_", "rod_screw", "tail_screw", "guide_screw", "clip_screw", "lidar_screw"))


def _panel(t):
    return lambda n: n in (f"belt_panel_{t}", f"camera_{t}", f"cam_window_{t}", f"cam_plug_{t}", f"speaker_{t}", *(("charge_socket", "lte_ant", "wifi_ant0", "wifi_ant1") if t == "R" else ("power_button",))) or n.startswith((f"camera_screw_{t}", f"light_pcb_{t}", f"light_lens_{t}"))


def _rim(t, i):
    """A piece of the printed rim with its nuts."""
    n = {f"plate_rim_{t}{i}"} | {f"rim_nut{j}_{t}" for j, a in enumerate((*RIM_AT_ARCH, *RIM_AT_PLATE)) if sum(a > c for c in RIM_CUTS) == i}
    return lambda q: q in n


UNITS = [("contactor tray", lambda n: n in ("tray_main_L", "contactor", "contactor_studs", "contactor_screw0", "contactor_screw1")), ("mast", _mast), ("console", lambda n: n in ("console_lid", "estop", "estop_nut", "out_power", "out_eth", "usb_port")), ("belt panel F", _panel("F")), ("belt panel R", _panel("R")), ("computer", _comp), ("computer lid", lambda n: n in ("comp_cover","comp_fan") or n.startswith("fan_screw")), *[(f"lock {t}", re.compile(rf"latch_(shaft|crank|case|cover|bolt\d)_{t}").fullmatch) for t in "FR"], ("front drawer", _drawer("F")), ("rear drawer", _drawer("R")), ("battery pack L", _pack("L")), ("battery pack R", _pack("R")), *[(f"rim piece {t}{i}", _rim(t, i)) for t in "LR" for i in range(5)]]
