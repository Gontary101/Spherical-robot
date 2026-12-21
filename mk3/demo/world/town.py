"""Houses round the square: fronts with recessed windows, sills, cornices, roofs, doors and shop fronts; the glazed entrance of the main building."""
import math

import bpy
import numpy as np

import bl
import layout as L
import units  # noqa: F401  (its materials)
from bl import MATS, MB, Nodes, pbr, plain, unit

UP = np.array([0, 0, 1.0])
TONES = dict(ochre=(0.95, 0.70, 0.40), cream=(1.0, 0.90, 0.72), salmon=(0.96, 0.66, 0.50), white=(1.0, 0.97, 0.90), sage=(0.74, 0.80, 0.66), grey=(0.80, 0.80, 0.78), rose=(0.93, 0.75, 0.66), sand=(0.97, 0.82, 0.60))


def _plaster(tone, z0):
    def build(m):
        n = Nodes(m)
        f = bl.tex_files("ph/painted_plaster_wall_2k")
        g = bl.tex_files("ph/plastered_wall_2k")
        v = n.uv(3.1)
        c = n.hsv(n.img(f["color"], v), s=0.15, v=1.12)
        c = n.mix(c, n.hsv(n.img(f["color"], n.uv(11.0, 0.5)), s=0.0, v=1.55), 0.5, "MULTIPLY")
        c = n.mix(c, tone, 1.0, "MULTIPLY")
        p = n.pos()
        q = n.new("ShaderNodeVectorMath", {0: p, 1: (1.0, 1.0, 0.07)}, operation="MULTIPLY")
        streak = n.ramp(n.noise(2.6, q.outputs[0], 6, 0.65), 0.46, 0.75, 0.0, 0.42)
        z = n.new("ShaderNodeSeparateXYZ", {0: p}).outputs[2]
        foot = n.ramp(n.math("ADD", n.math("SUBTRACT", z, z0), n.ramp(n.noise(1.8, detail=6), 0.2, 0.8, -0.35, 0.35)), 0.25, 1.1, 0.55, 0.0)
        c = n.mix(c, n.mix(c, (0.30, 0.26, 0.21), 1.0, "MULTIPLY"), n.math("MAXIMUM", streak, foot))
        c = n.mix(c, (0.62, 0.58, 0.50), n.math("MULTIPLY", n.ramp(n.noise(0.9, detail=9, rough=0.7), 0.67, 0.69), 0.55))      # bare patches
        n.bsdf(c, 0.88, 0.0, n.bump(n.noise(0.7, detail=2), 0.02, 0.25, n.normal(g["normal"], n.uv(1.6), 0.9)), Specular_IOR_Level=0.25)
    return build


for _k, _t in TONES.items():
    MATS["pl_" + _k] = _plaster(_t, L.Z1)
    MATS["pls_" + _k] = _plaster(_t, L.Z2)


def _window(m):
    """Opaque stand-in for glass with a room behind it: curtains, blinds and darkness under a slightly wavy double reflection. uv = 0..1 over the window."""
    n = Nodes(m)
    uv = n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]
    s = n.new("ShaderNodeSeparateXYZ", {0: uv})
    x, y, t = s.outputs[0], s.outputs[1], n.attr("tint")
    r1 = n.math("FRACT", n.math("MULTIPLY", t, 37.7))
    r2 = n.math("FRACT", n.math("MULTIPLY", t, 91.3))
    side = n.math("ABSOLUTE", n.math("SUBTRACT", x, 0.5))
    open_ = n.ramp(r1, 0.0, 1.0, 0.02, 0.62)
    wob = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", x, 14.0), 1: n.math("MULTIPLY_ADD", y, 0.5, n.math("MULTIPLY", t, 50.0))})
    fold = n.noise(1.0, wob.outputs[0], 3, 0.6)
    cur = n.ramp(n.math("SUBTRACT", n.math("MULTIPLY_ADD", fold, 0.05, side), open_), 0.0, 0.01)
    cloth = n.mul((0.52, 0.49, 0.43, 1.0), n.ramp(fold, 0.25, 0.75, 0.35, 1.0))
    room = n.mix((0.006, 0.006, 0.007), (0.040, 0.030, 0.022), n.math("MULTIPLY", n.ramp(y, 1.0, 0.0), n.ramp(n.noise(3.0, uv, 3), 0.3, 0.7)))
    c = n.mix(room, cloth, n.math("MULTIPLY", cur, 0.62))
    blind = n.math("MULTIPLY", n.math("GREATER_THAN", y, n.ramp(r2, 0.62, 1.0, 1.0, 0.25)), 0.75)
    slat = n.ramp(n.math("SINE", n.math("MULTIPLY", y, 260.0)), -1, 1, 0.6, 1.0)
    c = n.mix(c, n.mul((0.42, 0.40, 0.36, 1.0), slat), blind)
    w = n.noise(0.55, detail=1)
    nn = n.bump(w, 0.010, 0.35)
    dust = n.ramp(n.noise(6, detail=6), 0.4, 0.8, 0.012, 0.05)
    n.bsdf(c, dust, 0.0, nn, Specular_IOR_Level=0.75, Coat_Weight=1.0, Coat_Roughness=0.01, Coat_IOR=1.5)


MATS["window"] = _window
bl.pane("pane")
pbr("ashlar", "ph/sandstone_blocks_08_2k", 3.0, val=1.12, sat=0.55, macro=0.08, nstr=1.2, dirt=0.30)
pbr("ashlar_top", "ph/sandstone_blocks_08_2k", 3.0, val=1.20, sat=0.45, macro=0.06, nstr=0.35, dirt=0.18)
pbr("trim", "ph/plastered_wall_03_2k", 2.4, val=1.45, sat=0.35, macro=0.08, nstr=0.5, dirt=0.35, tone=(1.0, 0.95, 0.86))
pbr("plinth", "acg/Granite005B_2K", 0.6, val=0.55, sat=0.35, macro=0.10, nstr=0.4, dirt=0.4)
pbr("rooftile", "ph/clay_roof_tiles_02_2k", 3.6, val=0.62, sat=0.72, macro=0.14, nstr=1.0, dirt=0.4)
pbr("roofslate", "ph/roof_slates_02_2k", 3.0, val=0.42, sat=0.4, macro=0.12, nstr=1.0, tone=(0.86, 0.92, 1.0))
plain("frame_white", (0.66, 0.65, 0.61), 0.42, noise=0.10, scale=9, bump=0.0004, bscale=90)
plain("frame_green", (0.030, 0.062, 0.045), 0.40, noise=0.10, scale=9)
plain("frame_brown", (0.085, 0.045, 0.024), 0.45, noise=0.12, scale=9)
plain("shutter_green", (0.045, 0.090, 0.066), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("shutter_blue", (0.085, 0.125, 0.150), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("shutter_brown", (0.13, 0.070, 0.038), 0.55, noise=0.14, scale=7, tintk=0.2)
plain("zinc", (0.30, 0.31, 0.32), 0.48, 0.8, noise=0.18, scale=6)
plain("copper", (0.15, 0.085, 0.055), 0.5, 0.7, noise=0.20, scale=6, wear=(0.10, 0.19, 0.15))
plain("bronze", (0.075, 0.058, 0.042), 0.38, 0.75, noise=0.10, scale=12)
plain("brass", (0.52, 0.36, 0.14), 0.28, 1.0, noise=0.10, scale=30)
pbr("door_wood", "acg/Wood049_1K", 0.9, val=0.42, sat=0.9, macro=0.05, tone=(0.75, 0.52, 0.36), spec=0.5)
plain("letters", (0.045, 0.038, 0.030), 0.35, 0.8, noise=0.08, scale=30)
plain("enamel", (0.010, 0.050, 0.20), 0.16, noise=0.03, scale=20, Coat_Weight=0.5)
plain("enamel_white", (0.80, 0.80, 0.77), 0.18, noise=0.03, scale=20)
plain("awning_red", (0.33, 0.040, 0.030), 0.85, noise=0.10, scale=5)
plain("awning_cream", (0.70, 0.64, 0.50), 0.85, noise=0.10, scale=5)
plain("dark_room", (0.030, 0.024, 0.020), 0.8, noise=0.1, scale=2)
pbr("brick", "ph/white_sandstone_bricks_03_2k", 1.6, val=0.55, sat=0.8, macro=0.1, tone=(1.0, 0.62, 0.45))


class Face:
    """A front: o = its lower left corner seen from outside, n = outward normal; a runs to the right, z up, d outward."""

    def __init__(self, b, o, n):
        self.b, self.o, self.n = b, np.asarray(o, float), np.asarray(n, float)
        self.u = np.cross(UP, self.n)
        self.R = np.stack([self.u, -self.n, UP], 1)

    def P(self, a, z, d=0.0):
        return self.o + a * self.u + z * UP + d * self.n

    def quad(self, a0, a1, z0, z1, d, m, uv=None, tint=0.0):
        self.b.quad([self.P(a0, z0, d), self.P(a1, z0, d), self.P(a1, z1, d), self.P(a0, z1, d)], m, uv if uv is not None else [(a0, z0), (a1, z0), (a1, z1), (a0, z1)], tint, uvoff=False)

    def box(self, a0, a1, z0, z1, d0, d1, m, r=0.004, tint=0.0):
        self.b.box(self.P((a0 + a1) / 2, (z0 + z1) / 2, (d0 + d1) / 2), ((a1 - a0) / 2, (d1 - d0) / 2, (z1 - z0) / 2), m, r, self.R, tint)

    def wall(self, a0, a1, z0, z1, holes, m, low=None, zlow=0.0):
        """Wall with openings [(a0, a1, z0, z1)]; the strip below zlow in another material."""
        A = sorted({a0, a1, *[h[k] for h in holes for k in (0, 1)]})
        Z = sorted({z0, z1, *[h[k] for h in holes for k in (2, 3)], *([zlow] if low else [])})
        for p, q in zip(A[:-1], A[1:]):
            run = None
            for s, t in zip(Z[:-1], Z[1:]):
                if any(h[0] - 1e-6 < (p + q) / 2 < h[1] + 1e-6 and h[2] - 1e-6 < (s + t) / 2 < h[3] + 1e-6 for h in holes):
                    continue
                self.quad(p, q, s, t, 0.0, low if low and t <= zlow + 1e-6 else m)
            del run

    def reveal(self, a0, a1, z0, z1, d, m, floor=True):
        P = self.P
        for q in (((a0, z0), (a0, z1)), ((a1, z1), (a1, z0)), ((a0, z1), (a1, z1))) + ((((a1, z0), (a0, z0)),) if floor else ()):
            (a, s), (c, t) = q
            v = [P(a, s, 0), P(a, s, -d), P(c, t, -d), P(c, t, 0)]
            ln = abs(a - c) + abs(s - t)
            self.b.quad(v, m, [(0, 0), (d, 0), (d, ln), (0, ln)])

    def window(self, a, z, w, h, frame="frame_white", wall="trim", depth=0.17, bars=1, trim=0.13, head=0.0, sill="trim", shutters=None, r=None, arch=False):
        """Window with the middle of its sill at (a, z)."""
        r = r or self.b.r
        a0, a1, z1 = a - w / 2, a + w / 2, z + h
        self.reveal(a0, a1, z, z1, depth + 0.03, wall)
        f, d0, d1 = 0.055, -depth - 0.03, -depth + 0.035
        self.box(a0, a0 + f, z, z1, d0, d1, frame)
        self.box(a1 - f, a1, z, z1, d0, d1, frame)
        self.box(a0 + f, a1 - f, z1 - f, z1, d0, d1, frame)
        self.box(a0 + f, a1 - f, z, z + f + 0.015, d0, d1, frame)
        t = float(r.uniform(0, 1))
        zt = z + h * 0.70 if h > 1.5 else z1 - f
        self.box(a - 0.05, a + 0.05, z + f + 0.015, zt, d0, d1 + 0.012, frame)
        if h > 1.5:
            self.box(a0 + f, a1 - f, zt, zt + 0.055, d0, d1 + 0.008, frame)
        for k in range(bars):
            zz = z + f + (zt - z - f) * (k + 1) / (bars + 1)
            for s in (-1, 1):
                self.box(min(a + s * 0.05, a + s * (w / 2 - f)), max(a + s * 0.05, a + s * (w / 2 - f)), zz - 0.013, zz + 0.013, d0 + 0.02, d1 - 0.012, frame, r=0.003)
        ed = -depth - 0.005
        for p, q, s, e in ([(a0 + f, a - 0.05, z + f, zt), (a + 0.05, a1 - f, z + f, zt)] + ([(a0 + f, a1 - f, zt + 0.05, z1 - f)] if h > 1.5 else [])):
            k = self.b.r.normal(0, 0.0016, 3)                # panes never hang exactly parallel
            uv = [((p - a0) / w, (s - z) / h), ((q - a0) / w, (s - z) / h), ((q - a0) / w, (e - z) / h), ((p - a0) / w, (e - z) / h)]
            v = np.array([self.P(p, s, ed), self.P(q, s, ed), self.P(q, e, ed), self.P(p, e, ed)])
            self.b.raw(v, np.array([[0, 1, 2, 3]]), "window", uv, np.tile(unit(self.n + k), (4, 1)), t, uvoff=False)
        if sill:
            self.box(a0 - 0.05, a1 + 0.05, z - 0.055, z - 0.001, -depth + 0.02, 0.065, sill, r=0.006)
        if trim:
            for p, q in ((a0 - trim, a0 - 0.001), (a1 + 0.001, a1 + trim)):
                self.box(p, q, z + 0.001, z1, 0.001, 0.030, wall, r=0.005)
            self.box(a0 - trim, a1 + trim, z1 + 0.001, z1 + trim * 1.15, 0.001, 0.036, wall, r=0.005)
        if head:
            self.box(a0 - trim - 0.05, a1 + trim + 0.05, z1 + trim * 1.15 + 0.001, z1 + trim * 1.15 + 0.07, 0.001, head, wall, r=0.008)
        if shutters:
            for s in (-1, 1):
                if r.random() < 0.06:
                    continue
                q = w / 2 - 0.01
                c = a + s * (w / 2 + trim + 0.012 + q / 2)
                tn = float(r.uniform(-1, 1))
                e0, e1 = c - q / 2, c + q / 2
                for p in ((e0, e0 + 0.055), (e1 - 0.055, e1)):
                    self.box(*p, z, z1, 0.012, 0.045, shutters, r=0.003, tint=tn)
                for p in ((z, z + 0.075), (z + h * 0.48, z + h * 0.48 + 0.07), (z1 - 0.075, z1)):
                    self.box(e0 + 0.055, e1 - 0.055, *p, 0.012, 0.043, shutters, r=0.003, tint=tn)
                m = int(h / 0.052)
                for i in range(m):
                    zz = z + 0.075 + (h - 0.15) * i / m
                    y = [self.P(e0 + 0.055, zz, 0.040), self.P(e1 - 0.055, zz, 0.040), self.P(e1 - 0.055, zz + 0.055, 0.016), self.P(e0 + 0.055, zz + 0.055, 0.016)]
                    self.b.quad(y, shutters, None, tn)

    def cornice(self, a0, a1, z, prof, m):
        """Moulding: prof = [(z above, how far it stands out)] stepwise."""
        for (h0, d0), (h1, _) in zip(prof[:-1], prof[1:]):
            self.box(a0, a1, z + h0, z + h1 - 0.0005, 0.001, d0, m, r=0.007)

    def door(self, a, z, w, h, m="door_wood", frame="trim", r=None):
        a0, a1, z1 = a - w / 2, a + w / 2, z + h
        self.reveal(a0, a1, z, z1, 0.22, frame)
        self.box(a0, a1, z + h - 0.42, z + h - 0.36, -0.20, -0.12, m)
        self.quad(a0 + 0.001, a1 - 0.001, z + h - 0.36, z1, -0.16, "window", [(0, 0.1), (1, 0.1), (1, 0.5), (0, 0.5)], 0.3)
        q = w / 2 if w > 1.25 else w
        for k in range(int(round(w / q))):
            p = a0 + k * q
            self.box(p + 0.004, p + q - 0.004, z + 0.012, z + h - 0.424, -0.20, -0.15, m, r=0.004)
            for zz, hh in ((z + 0.18, 0.62), (z + 0.92, (h - 0.42) - 1.10)):
                self.box(p + 0.12, p + q - 0.12, zz, zz + hh, -0.1495, -0.132, m, r=0.010)
        self.b.rev([(0.011, 0), (0.011, 0.045), (0.028, 0.055), (0.030, 0.07), (0.022, 0.085), (0.0001, 0.088)], "brass", 20, c=self.P(a + 0.07 if q < w else a1 - 0.09, z + 1.05, -0.1495), R=np.stack([self.u, UP, self.n], 1) @ np.diag([1, 1, 1.0]))
        self.box(a0 - 0.02, a1 + 0.02, z - 0.1592, z + 0.010, 0.002, 0.18, "plinth", r=0.010)
        self.box(a0 + 0.001, a1 - 0.001, z - 0.02, z + 0.010, -0.21, 0.001, "plinth", r=0.002)
        for p, e in ((a0 - 0.16, a0 - 0.001), (a1 + 0.001, a1 + 0.16)):
            self.box(p, e, z + 0.011, z1, 0.001, 0.045, frame, r=0.006)
        self.box(a0 - 0.16, a1 + 0.16, z1 + 0.001, z1 + 0.20, 0.001, 0.055, frame, r=0.006)
        self.box(a0 - 0.24, a1 + 0.24, z1 + 0.2005, z1 + 0.28, 0.001, 0.16, frame, r=0.010)


def pipe(F, a, z0, z1, m="zinc"):
    F.b.tube([F.P(a, z0 + 0.12, 0.085), F.P(a, z1 - 0.55, 0.085), F.P(a, z1 - 0.25, 0.30), F.P(a, z1 - 0.06, 0.40)], 0.045, m, 12)
    for z in np.arange(z0 + 1.0, z1 - 1.0, 2.2):
        F.b.rev([(0.046, -0.012), (0.051, -0.012), (0.051, 0.012), (0.046, 0.012)], m, 14, c=F.P(a, z, 0.085))


def roof(F, a0, a1, zt, depth, m, pitch=36, over=0.42):
    """Gable roof over a house whose front is F; eaves with a gutter."""
    k = math.tan(math.radians(pitch))
    ln = 1 / math.cos(math.radians(pitch))
    half = depth / 2
    zr = zt + half * k
    e = over
    P = F.P
    F.b.quad([P(a0, zt - e * k + 0.10, e), P(a1, zt - e * k + 0.10, e), P(a1, zr + 0.10, -half), P(a0, zr + 0.10, -half)], m, [(a0, 0), (a1, 0), (a1, (half + e) * ln), (a0, (half + e) * ln)], uvoff=False)
    F.b.quad([P(a1, zt + 0.10 - e * k, -depth - e), P(a0, zt + 0.10 - e * k, -depth - e), P(a0, zr + 0.10, -half), P(a1, zr + 0.10, -half)], m, [(a0, 0), (a1, 0), (a1, (half + e) * ln), (a0, (half + e) * ln)], uvoff=False)
    F.b.quad([P(a0, zt - 0.02, 0.0), P(a1, zt - 0.02, 0.0), P(a1, zt - e * k + 0.06, e), P(a0, zt - e * k + 0.06, e)][::-1], "frame_brown")      # soffit
    F.b.tube([P(a0 + 0.02, zr + 0.12, -half), P(a1 - 0.02, zr + 0.12, -half)], 0.10, m, 10)
    a = np.linspace(math.pi * 0.02, -math.pi * 1.02, 9)                                                    # gutter, half round
    zg, dg, r = zt - e * k + 0.13, e + 0.06, 0.07
    G = np.array([[P(x, zg + r * math.sin(t), dg - r * math.cos(t)) for t in a] for x in (a0 + 0.01, a1 - 0.01)])
    F.b.sheet(G, "zinc")
    F.b.sheet(G - 0.0, "zinc", flip=True)
    return zr


def gable(F, a, side, z0, zt, depth, m, pitch=36):
    """Side wall of a house at a (side -1 left, +1 right) up to the roof."""
    k = math.tan(math.radians(pitch))
    p = [F.P(a, z0, 0), F.P(a, zt, 0), F.P(a, zt + depth / 2 * k, -depth / 2), F.P(a, zt, -depth), F.P(a, z0, -depth)]
    uv = np.array([(0, z0), (0, zt), (depth / 2, zt + depth / 2 * k), (depth, zt), (depth, z0)])
    f = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 4]])
    F.b.raw(p, f if side < 0 else f[:, ::-1], m, uv, np.tile(F.u * side, (5, 1)), 0.0, uvoff=False)


def chimney(F, a, d, z0, z1):
    F.box(a - 0.35, a + 0.35, z0, z1, d - 0.28, d + 0.28, "brick", r=0.01)
    F.box(a - 0.40, a + 0.40, z1 + 0.001, z1 + 0.08, d - 0.33, d + 0.33, "trim", r=0.01)
    for s in (-0.17, 0.17):
        F.b.rev([(0.10, z1 + 0.081), (0.085, z1 + 0.42), (0.105, z1 + 0.43), (0.105, z1 + 0.47), (0.07, z1 + 0.47), (0.07, z1 + 0.2)], "rooftile", 14, c=F.P(a + s, -F.o[2], d) * (1, 1, 1))


def shopfront(F, a0, a1, z, h, r, sign=None, m="frame_green", awning=None):
    """Shop window: timber front with a door; behind the panes a shallow lit room with shelves."""
    w = a1 - a0
    F.reveal(a0, a1, z, z + h, 0.10, m)
    F.box(a0, a1, z + h - 0.42, z + h, -0.10, 0.05, m, r=0.006)                                             # fascia
    F.box(a0 - 0.06, a1 + 0.06, z + h + 0.001, z + h + 0.07, 0.001, 0.13, m, r=0.010)
    da = a0 + 0.95 if r.random() < 0.5 else a1 - 0.95
    seg = [(a0, da - 0.5), (da + 0.5, a1)]
    for p, q in seg:
        if q - p < 0.4:
            continue
        F.box(p, q, z, z + 0.52, -0.10, 0.0, m, r=0.006)
        k = max(1, int(round((q - p) / 1.3)))
        for i in range(k):
            c, d = p + (q - p) * i / k, p + (q - p) * (i + 1) / k
            F.box(c + 0.06, d - 0.06, z + 0.09, z + 0.43, 0.0005, 0.018, m, r=0.007)
        for i in range(k + 1):
            c = p + (q - p) * i / k
            F.box(max(p, c - 0.03), min(q, c + 0.03), z + 0.52, z + h - 0.42, -0.10, -0.03, m, r=0.004)
        F.quad(p, q, z + 0.52, z + h - 0.42, -0.07, "pane")
    F.box(da - 0.5, da - 0.44, z, z + h - 0.42, -0.10, -0.02, m)
    F.box(da + 0.44, da + 0.5, z, z + h - 0.42, -0.10, -0.02, m)
    F.box(da - 0.439, da + 0.439, z + 0.015, z + 0.40, -0.09, -0.045, m)
    F.box(da - 0.439, da + 0.439, z + 2.05, z + 2.12, -0.09, -0.045, m)
    for s in (-1, 1):
        F.box(da + s * 0.439 - (0.08 if s > 0 else 0), da + s * 0.439 + (0.08 if s < 0 else 0), z + 0.4005, z + 2.0495, -0.09, -0.045, m)
    F.quad(da - 0.36, da + 0.36, z + 0.40, z + 2.05, -0.067, "pane")
    F.quad(da - 0.439, da + 0.439, z + 2.12, z + h - 0.42, -0.067, "pane")
    F.b.tube([F.P(da + 0.33, z + 0.95, -0.02), F.P(da + 0.33, z + 1.30, -0.02)], 0.012, "brass", 10)
    F.box(a0 + 0.001, a1 - 0.001, z - 0.05, z + 0.004, -0.12, -0.002, "plinth", r=0.003)
    # the room: back wall, floor, ceiling, shelves
    D = 2.4
    z1 = z + h - 0.3
    F.quad(a0, a1, z, z1, -D, "shop_wall")
    for a, s in ((a0, 1), (a1, -1)):
        q = [F.P(a, z, -0.11), F.P(a, z, -D), F.P(a, z1, -D), F.P(a, z1, -0.11)]
        F.b.quad(q if s < 0 else q[::-1], "shop_wall")
    F.b.quad([F.P(a0, z + 0.003, -0.11), F.P(a1, z + 0.003, -0.11), F.P(a1, z + 0.003, -D), F.P(a0, z + 0.003, -D)], "shop_floor")
    F.b.quad([F.P(a0, z1, -D), F.P(a1, z1, -D), F.P(a1, z1, -0.11), F.P(a0, z1, -0.11)], "shop_wall")
    for zz in (0.9, 1.35, 1.8, 2.25):
        if z + zz < z1 - 0.2:
            F.box(a0 + 0.2, a1 - 0.2, z + zz - 0.03, z + zz, -D + 0.002, -D + 0.30, "door_wood", r=0.003)
            a = a0 + 0.3
            while a < a1 - 0.5:
                bw, bh = float(r.uniform(0.05, 0.16)), float(r.uniform(0.10, 0.30))
                if r.random() < 0.8:
                    F.box(a, a + bw, z + zz + 0.001, z + zz + bh, -D + 0.06, -D + 0.06 + min(bw, 0.16), str(r.choice(["cardboard", "sign_white", "enamel", "awning_red", "shutter_green", "door_wood", "brass"])), r=0.004)
                a += bw + float(r.uniform(0.02, 0.12))
    F.box(a0 + 0.6, a1 - 0.6, z + 0.004, z + 1.02, -D + 0.9, -D + 1.45, "door_wood", r=0.01)
    F.quad((a0 + a1) / 2 - w * 0.35, (a0 + a1) / 2 + w * 0.35, z1 - 0.32, z1 - 0.28, -1.2, "shop_glow")
    if sign:
        letters(F, sign, (a0 + a1) / 2, z + h - 0.21, 0.24, 0.051, "sign_white")
    if awning:
        n = max(4, int((a1 - a0) / 0.24))
        za, out, dr = z + h + 0.02, 1.25, 0.62
        for i in range(n):
            c, d = a0 + (a1 - a0) * i / n, a0 + (a1 - a0) * (i + 1) / n
            mm = awning if i % 2 else "awning_cream"
            v = [F.P(c, za - dr, out), F.P(d, za - dr, out), F.P(d, za, 0.14), F.P(c, za, 0.14)]
            F.b.quad(v, mm)
            F.b.quad([x - np.array([0, 0, 0.004]) for x in v][::-1], mm)
            y = [F.P(c, za - dr - 0.20, out + 0.004), F.P((c + d) / 2, za - dr - 0.225, out + 0.004), F.P(d, za - dr - 0.20, out + 0.004), F.P(d, za - dr, out), F.P(c, za - dr, out)]
            F.b.raw(y, np.array([[0, 1, 3], [0, 3, 4], [1, 2, 3]]), mm, None, np.tile(F.n, (5, 1)))
        F.b.tube([F.P(a0, za - dr + 0.004, out - 0.02), F.P(a1, za - dr + 0.004, out - 0.02)], 0.016, "steel_paint", 8)
        for a in (a0 + 0.05, a1 - 0.05):
            F.b.tube([F.P(a, z + h - 0.75, 0.05), F.P(a, za - dr + 0.004, out - 0.03)], 0.012, "steel_paint", 8)


def letters(F, s, a, z, size, d, m, depth=0.02, font="Poppins-SemiBold.ttf"):
    me = bl.text(s, size, font, depth, 0.0008)
    v, t = bl.arrays(me)
    q = F.P(a, z, d + depth / 2) + v[:, :1] * F.u + v[:, 1:2] * UP + v[:, 2:3] * F.n
    w = q[t.ravel()]
    k = np.arange(len(w)).reshape(-1, 3)
    fn = unit(np.cross(w[k[:, 1]] - w[k[:, 0]], w[k[:, 2]] - w[k[:, 0]]))
    F.b.raw(w, k, m, None, np.repeat(fn, 3, 0))
    bpy.data.meshes.remove(me)


plain("shop_wall", (0.50, 0.42, 0.31), 0.8, noise=0.08, scale=3)
plain("shop_floor", (0.16, 0.10, 0.06), 0.35, noise=0.08, scale=5)
bl.glow("shop_glow", (1.0, 0.74, 0.45), 26.0)


def house(b, o, n, w, zg, tone, r, depth=10.0, floors=3, gf=3.5, fh=2.95, shop=None, style=0, zfoot=None, side=(0, 0), rooftop="rooftile", awning=None, door=True):
    """One house: front width w, ground level zg (absolute), side = (left, right): 1 where the side wall is seen."""
    F = Face(b, (o[0], o[1], 0.0), n)
    H = zg + gf + fh * (floors - 1) + 0.35
    zf = zg - 0.3 if zfoot is None else zfoot
    pl = ("pls_" if zg > 0.6 else "pl_") + tone
    frame = ("frame_white", "frame_white", "frame_green", "frame_brown")[style % 4]
    shut = (None, "shutter_green", "shutter_blue", "shutter_brown", None)[style % 5]
    n_ax = max(2, int(round((w - 0.9) / (2.15 if shut else 1.95))))
    ax = [w * (i + 0.5) / n_ax for i in range(n_ax)]
    ww, wh = (0.98, 1.62) if shut else (1.05, 1.72)
    holes, wins = [], []
    for f in range(1, floors):
        z = zg + gf + (f - 1) * fh + 0.85
        hh = wh * (0.82 if f == floors - 1 and floors > 3 else 1.0)
        for a in ax:
            wins.append((a, z, ww, hh))
    zs = zg + 0.02
    gdoor = None
    if shop:
        holes.append((0.45, w - 0.45, zs, zs + gf - 0.45))
    else:
        gdoor = int(r.integers(0, n_ax)) if door else -1
        for i, a in enumerate(ax):
            if i == gdoor:
                holes.append((a - 0.575, a + 0.575, zs + 0.14, zs + 0.14 + 2.55))
            else:
                wins.append((a, zg + 1.05, ww, wh * 0.95))
    holes += [(a - q / 2, a + q / 2, z, z + h) for a, z, q, h in wins]
    F.wall(0, w, zf, H, holes, pl, "plinth", zg + 0.55)
    F.box(0.0, w, zg + 0.551, zg + 0.60, 0.001, 0.030, "trim", r=0.008) if not shop and gdoor == -1 else None
    for a, z, q, h in wins:
        F.window(a, z, q, h, frame, "trim", shutters=shut if z > zg + 2 else None, head=0.10 if style % 3 == 0 and z > zg + 2 else 0.0, r=r)
    if gdoor is not None and gdoor >= 0:
        F.door(ax[gdoor], zs + 0.14, 1.15, 2.55, "door_wood" if style % 2 else "shutter_green")
        if r.random() < 0.8:
            q = ax[gdoor] + 0.95
            F.box(q - 0.09, q + 0.09, zg + 2.05, zg + 2.21, 0.001, 0.008, "enamel", r=0.002)
            letters(F, str(int(r.integers(2, 40))), q, zg + 2.13, 0.11, 0.0082, "enamel_white", 0.001)
    if shop:
        shopfront(F, 0.45, w - 0.45, zs, gf - 0.45, r, shop, ("frame_green", "frame_brown", "shutter_blue")[style % 3], awning)
        F.cornice(0, w, zg + gf + 0.10, [(0, 0.04), (0.10, 0.09), (0.16, 0)], "trim")
    F.cornice(0, w, H - 0.36, [(0, 0.05), (0.10, 0.11), (0.20, 0.20), (0.30, 0)], "trim")
    zr = roof(F, 0.0, w, H, depth, rooftop)
    for k, a in ((0, 0.0), (1, w)):
        gable(F, a, 1 if k else -1, H if side[k] else zf, H, depth, pl)
        if side[k]:                                          # a side one can see: windows on every floor
            nn = F.u * (1 if k else -1)
            S = Face(b, F.P(a if k else 0.0, 0.0, 0.0 if k else -depth), nn)
            m = max(2, int(depth / 2.9))
            sw = [(depth * (i + 0.5) / m, zg + (1.05 if q == 0 else gf + (q - 1) * fh + 0.85), 0.95, wh * 0.95) for i in range(m) for q in range(floors) if r.random() < 0.8]
            S.wall(0, depth, zf, H, [(c - q / 2, c + q / 2, z, z + h) for c, z, q, h in sw], pl, "plinth", max(zf + 0.3, zg + 0.55))
            for c, z, q, h in sw:
                S.window(c, z, q, h, frame, "trim", shutters=shut if z > zg + 2 else None, r=r)
    F.b.quad([F.P(w, zf, -depth), F.P(0, zf, -depth), F.P(0, H, -depth), F.P(w, H, -depth)], pl)
    pipe(F, w - 0.16, zg, H)
    chimney(F, w * float(r.uniform(0.2, 0.8)), -depth / 2 + float(r.uniform(-1.5, -0.6)), H + 1.5, zr + float(r.uniform(0.9, 1.5)))
    return F, H


def row(name, coll, o, n, widths, zg, r, first=0, **k):
    """Houses side by side, one object each."""
    F = Face(None, (*o, 0), n)
    a = 0.0
    tones = ["cream", "ochre", "white", "salmon", "sage", "sand", "rose", "grey"]
    out = []
    for i, w in enumerate(widths):
        b = MB(first * 31 + i + 100)
        p = F.P(a, 0)
        q = k.get("per", {}).get(i, {})
        kw = dict(tone=tones[(first + i * 3) % 8], floors=3 + int(r.random() < 0.35), gf=float(r.uniform(3.3, 3.8)), fh=float(r.uniform(2.85, 3.1)), style=int(r.integers(0, 60)), rooftop="rooftile" if r.random() < 0.75 else "roofslate")
        kw.update({c: v for c, v in k.items() if c != "per"})
        kw.update(q)
        house(b, p, n, w - 0.02, zg if not callable(zg) else zg(p), r=np.random.default_rng(first * 97 + i), **kw)
        out.append(b.obj(f"{name}{i}", coll))
        a += w
    return out


# ------------------------------------------------------------------ the main building with the entrance
def main_front(coll):
    b = MB(500)
    x, y0, y1 = L.X_WALL, L.Y_S, L.Y_N
    F = Face(b, (x, y1, 0.0), (-1, 0, 0))                    # a = Y_N - y
    A = lambda y: y1 - y                                      # noqa: E731
    W = y1 - y0
    z = L.Z2
    P = L.PORTAL
    ax = [-1.2 + 2.6 * k for k in range(-4, 6)]
    H = z + 11.4
    wins = [(A(y), z + 0.95, 1.30, 2.35, 0) for y in ax if y < P["y0"] - 1.2 or y > P["y1"] + 1.2]
    wins += [(A(y), z + 4.95, 1.20, 2.25, 1) for y in ax] + [(A(y), z + 8.35, 1.20, 1.65, 2) for y in ax]
    holes = [(a - w / 2, a + w / 2, s, s + h) for a, s, w, h, _ in wins] + [(A(P["y1"]), A(P["y0"]), z, z + P["h"])]
    lo = [h for h in holes if h[2] < z + 4]
    F.wall(0, W, z - 0.1, z + 4.05, lo, "ashlar", "plinth", z + 0.60)
    F.wall(0, W, z + 4.05, H, [h for h in holes if h[2] > z + 4], "ashlar_top")
    for a, s, w, h, k in wins:
        F.window(a, s, w, h, "frame_white", "trim", 0.22, bars=(2, 1, 1)[k], trim=0.17 if k < 2 else 0.12, head=(0.0, 0.22, 0.0)[k])
    F.cornice(0, W, z + 3.85, [(0, 0.05), (0.09, 0.12), (0.17, 0.19), (0.24, 0)], "trim")
    F.cornice(0, W, z + 7.85, [(0, 0.04), (0.08, 0.10), (0.15, 0)], "trim")
    F.cornice(0, W, H - 0.62, [(0, 0.06), (0.14, 0.12), (0.30, 0.34), (0.42, 0.44), (0.56, 0)], "trim")
    for i in range(int(W / 0.42)):                           # dentils
        a = 0.21 + i * 0.42
        F.box(a - 0.09, a + 0.09, H - 0.475, H - 0.3215, 0.121, 0.30, "trim", r=0.006)
    roof(F, 0, W, H, 10.0, "roofslate", 40, 0.50)
    for a in (0.22, W - 0.22):
        pipe(F, a, z, H, "copper")
    for a in (5.0, 13.0, 20.5):
        chimney(F, a, -6.2, H + 2.0, H + 5.4)
    # portal: stone jambs, bronze frame, panes; the way through is y -1.2 +- 0.5
    q0, q1 = A(P["y1"]), A(P["y0"])                          # left and right as seen from the square
    zt = z + P["h"]
    F.reveal(q0, q1, z + 0.0006, zt, 0.2485, "trim", False)
    for p, q in ((q0 - 0.24, q0 - 0.001), (q1 + 0.001, q1 + 0.24)):
        F.box(p, q, z + 0.001, zt + 0.0, 0.001, 0.022, "trim", r=0.006)
    F.box(q0 - 0.24, q1 + 0.24, zt + 0.001, zt + 0.40, 0.001, 0.028, "trim", r=0.006)
    F.box(q0 - 0.32, q1 + 0.32, zt + 0.401, zt + 0.50, 0.001, 0.26, "trim", r=0.012)
    letters(F, "BIBLIOTHEK", (q0 + q1) / 2, zt + 0.205, 0.235, 0.036, "letters", 0.016, "Poppins-Medium.ttf")
    d0, d1 = -0.14, -0.04                                     # depth of the bronze frame
    D = L.DOOR
    a0, a1 = A(D["y"] + D["w"] / 2), A(D["y"] - D["w"] / 2)
    hd = z + D["h"]
    f = 0.05
    for p, q in ((q0, q0 + f), (a0 - f, a0), (a1, a1 + f), (q1 - f, q1)):
        F.box(p, q, z + 0.0005, zt, d0, d1, "bronze", r=0.003)
    for p, q in ((q0 + f, a0 - f), (a1 + f, q1 - f)):
        F.box(p, q, z + 0.0005, z + 0.12, d0, d1, "bronze", r=0.003)
        F.box(p, q, hd, hd + 0.08, d0, d1, "bronze", r=0.003)
        F.box(p, q, zt - f, zt, d0, d1, "bronze", r=0.003)
        m = (p + q) / 2
        F.box(m - 0.02, m + 0.02, z + 0.1201, hd - 0.0001, d0, d1, "bronze", r=0.003)
        for g0, g1 in ((p, m - 0.02), (m + 0.02, q)):
            F.quad(g0, g1, z + 0.12, hd, -0.09, "pane")
        F.quad(p, q, hd + 0.08, zt - f, -0.09, "pane")
    F.box(a0, a1, hd, hd + 0.08, d0, d1, "bronze", r=0.003)
    F.box(a0, a1, zt - f, zt, d0, d1, "bronze", r=0.003)
    F.quad(a0, a1, hd + 0.08, zt - f, -0.09, "pane")
    for zz in L.HINGES:                                       # hinge plates between frame and leaf
        b.abox(L.X_WALL + 0.1402, L.DOOR_LEAF["x"] - 0.0123, L.DOOR_LEAF["y"] - 0.009, L.DOOR_LEAF["y"] + 0.009, z + zz - 0.054, z + zz + 0.054, "inox", r=0.001)
    b.obj("main_building", coll)
    # door leaf: glass in a bronze frame, bar handles; origin on the hinge axis, closed = along -y
    E = L.DOOR_LEAF
    b = MB(501)
    w, h, t, g = E["w"], E["h"], E["t"], 0.008
    for p in ((0, 0.075, g, g + h), (w - 0.075, w, g, g + h), (0.075, w - 0.075, g, g + 0.16), (0.075, w - 0.075, g + h - 0.09, g + h)):
        b.abox(p[0], p[1], -t / 2, t / 2, p[2], p[3], "bronze", r=0.003)
    b.quad([(0.075, 0, g + 0.16), (w - 0.075, 0, g + 0.16), (w - 0.075, 0, g + h - 0.09), (0.075, 0, g + h - 0.09)], "pane")
    for s in (-1, 1):
        y = s * L.HANDLE["d"]
        b.tube([(w - 0.115 + 0.075, y, L.HANDLE["z0"]), (w - 0.115 + 0.075, y, L.HANDLE["z1"])], L.HANDLE["r"], "inox", 16)
        for zz in (L.HANDLE["z0"] + 0.08, L.HANDLE["z1"] - 0.08):
            b.tube([(w - 0.04, s * t / 2, zz), (w - 0.04, y - s * L.HANDLE["r"] * 0.9, zz)], 0.008, "inox", 10, caps=False)
    for zz in L.HINGES:                                       # knuckles round the axis
        b.rev([(0.0001, zz - 0.055), (0.0115, zz - 0.055), (0.012, zz - 0.0545), (0.012, zz + 0.0545), (0.0115, zz + 0.055), (0.0001, zz + 0.055)], "inox", 20)
    a = math.radians(E["open"] - 90)
    o = b.obj("door_leaf", coll, (E["x"], E["y"], z), a)
    return o


def cafe_front(coll):
    b = MB(520)
    r = np.random.default_rng(52)
    n = (0, 1.0, 0)                                           # south side of the square, looking north
    F, H = house(b, (19.45, L.Y_S), n, 5.92, L.Z2, "salmon", r, floors=3, gf=3.75, fh=3.05, shop="CAFÉ AM PLATZ", style=6, awning="awning_red", depth=11.0, side=(0, 1), zfoot=0.0)
    b.obj("house_cafe", coll)
    b = MB(522)                                               # piers in the corners of the square, where the cornices of the main building end; wall of the yard
    b.abox(19.475, 19.985, L.Y_N + 0.03, L.Y_N + 1.0, L.Z2 + 0.0006, L.Z2 + 12.0, "pls_sage", r=0.01)
    b.obj("house_pier_n", coll)
    b = MB(523)
    b.abox(19.475, 19.985, L.Y_S - 1.0, L.Y_S - 0.03, L.Z2 + 0.0006, L.Z2 + 12.0, "pls_salmon", r=0.01)
    b.obj("house_pier_s", coll)
    b = MB(524)
    b.abox(13.56, 13.80, L.Y_S - 11.36, L.Y_S - 11.03, L.Z1 + 0.0006, 3.2, "wall_old", r=0.01)
    b.obj("house_yard_wall", coll)


def build(coll):
    r = np.random.default_rng(77)
    main_front(coll)
    Y, X = L.Y_N, L.X_NSIDE
    # north side of the square, a = towards +x is left to right seen from the south: n = (0,-1,0), u = (1,0,0)
    row("house_n", coll, (X, Y), (0, -1.0, 0), (5.9, 4.95), L.Z2, r, 1, depth=10.5, per={0: dict(tone="cream", floors=3, gf=3.7, shop="BUCHHANDLUNG", style=5, zfoot=-0.2, side=(1, 0)), 1: dict(tone="sage", floors=4, style=1)})
    # south side: cafe house from the corner x = 13.5
    cafe_front(coll)
    # east side of the street, north and south of the square: n = (-1,0,0), a runs towards -y
    row("house_ne", coll, (X, 47.0), (-1.0, 0, 0), (8.0, 7.6, 7.38), L.Z1, r, 2, depth=10.0)
    row("house_se", coll, (X, L.Y_S - 11.5), (-1.0, 0, 0), (7.8, 7.6, 7.5), L.Z1, r, 3, depth=12.0, per={0: dict(side=(1, 0))})
    # west side of the street: n = (1,0,0), a runs towards +y
    row("house_w", coll, (L.X_WEST, -3.5), (1.0, 0, 0), (8.6, 7.4, 9.2, 8.0, 8.8, 8.4), L.Z1, r, 4, depth=9.0, per={0: dict(tone="ochre", floors=3, style=1, side=(1, 0)), 1: dict(tone="white", shop="BÄCKEREI", style=1, awning="awning_red"), 2: dict(tone="rose", style=2), 3: dict(style=8)})
    # beyond the park
    row("house_park", coll, (-34.0, -48.0), (1.0, 0, 0), (9.0, 8.2, 9.6, 8.6, 9.4, 8.4), L.Z1, r, 7, depth=9.0)
    # street ends
    row("house_ne_end", coll, (L.X_WEST - 1, 47.0), (0, -1.0, 0), (8.0, 8.1), 0.0, r, 5, depth=10.0)
    row("house_se_end", coll, (X + 1, -47.0), (0, 1.0, 0), (8.2, 8.4, 9.0), 0.0, r, 6, depth=10.0)
