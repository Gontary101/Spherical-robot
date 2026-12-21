"""The lit room behind the entrance: polished terrazzo, timber slats, desk, shelves with books, lift."""
import math
import os

import bpy
import numpy as np

import bl
import ground
import layout as L
import town
from bl import MATS, MB, Nodes, pbr, plain
from street_things import put, tree_of


def _terrazzo(m):
    n = Nodes(m)
    f = bl.tex_files("acg/Terrazzo005_2K")
    v = n.uv(0.55)
    c = n.hsv(n.img(f["color"], v), s=0.6, v=n.ramp(n.noise(0.8, detail=4), 0.3, 0.7, 0.60, 0.70))
    c = n.mix(c, (0.40, 0.385, 0.36), 0.35)
    c = n.mix(c, (1.0, 0.94, 0.84), 1.0, "MULTIPLY")
    dust = n.ramp(n.noise(2.2, detail=8, rough=0.7), 0.40, 0.75, 0.10, 0.27)
    n.bsdf(c, dust, 0.0, n.bump(n.noise(0.9, detail=2), 0.004, 0.12), Specular_IOR_Level=0.55)


MATS["terrazzo"] = _terrazzo
plain("mat_rib", (0.030, 0.029, 0.028), 0.95, noise=0.10, scale=12, bump=0.002, bscale=300)
pbr("lobby_wall", "acg/PaintedPlaster017_2K", 2.6, val=1.18, sat=0.3, macro=0.03, nstr=0.5, tone=(1.0, 0.965, 0.90))
plain("ceiling", (0.78, 0.77, 0.74), 0.9, noise=0.02, scale=3)
pbr("oak", "acg/Wood049_1K", 1.1, val=0.95, sat=0.85, macro=0.05, tintk=0.12, spec=0.45)
pbr("oak_top", "acg/Wood049_1K", 1.6, val=0.82, sat=0.85, macro=0.05, rough=(0.2, 0.6), spec=0.5)
plain("skirting", (0.16, 0.12, 0.085), 0.45, noise=0.08, scale=8)
plain("felt", (0.045, 0.043, 0.040), 0.95, noise=0.05, scale=30)
plain("black_wood", (0.022, 0.020, 0.018), 0.45, noise=0.05, scale=30)
plain("mount", (0.74, 0.72, 0.68), 0.85)
plain("poster_a", (0.045, 0.21, 0.24), 0.5)
plain("poster_b", (0.60, 0.20, 0.050), 0.5)
plain("screen", (0.010, 0.010, 0.011), 0.12)
plain("lift_steel", (0.55, 0.55, 0.54), 0.34, 1.0, noise=0.08, scale=5)
bl.glow("panel_light", (1.0, 0.86, 0.68), 9.0)
bl.glow("led", (1.0, 0.45, 0.12), 6.0)


def _book(m):
    n = Nodes(m)
    t = n.attr("tint")
    r = n.new("ShaderNodeValToRGB", {0: t})
    r.color_ramp.interpolation = "CONSTANT"
    cs = [(0.0, (0.16, 0.030, 0.024)), (0.11, (0.030, 0.055, 0.12)), (0.22, (0.50, 0.44, 0.33)), (0.33, (0.035, 0.080, 0.055)), (0.44, (0.36, 0.17, 0.050)), (0.55, (0.60, 0.57, 0.50)), (0.66, (0.055, 0.050, 0.050)), (0.77, (0.30, 0.050, 0.070)), (0.88, (0.10, 0.17, 0.21))]
    e = r.color_ramp.elements
    while len(e) < len(cs):
        e.new(0.5)
    for q, (p, c) in zip(e, cs):
        q.position, q.color = p, (*c, 1)
    n.bsdf(n.hsv(r.outputs[0], v=n.ramp(n.noise(18), 0.2, 0.8, 0.8, 1.15)), 0.55, Specular_IOR_Level=0.4)


MATS["book"] = _book


def poster(F, a, z, w, h, title, sub, m, col="sign_white"):
    F.box(a - w / 2, a + w / 2, z, z + h, 0.0006, 0.0016, m, r=0)
    F.box(a - w * 0.36, a + w * 0.36, z + h * 0.30, z + h * 0.70, 0.0017, 0.0019, col, r=0)
    F.b.rev([(w * 0.17, 0.0), (w * 0.17, 0.0002), (0.0001, 0.0002)], m, 40, c=F.P(a + w * 0.1, z + h * 0.5, 0.002), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
    town.letters(F, title, a, z + h * 0.85, w * 0.13, 0.0017, col, 0.0004, "Poppins-Bold.ttf")
    town.letters(F, sub, a, z + h * 0.14, w * 0.062, 0.0017, col, 0.0004, "Poppins-Medium.ttf")


def photo(name, az, el, fov, w=512, h=724):
    """A framed photograph: a view into the sky scan (its houses and bridges are not used anywhere else)."""
    p = os.path.join(bl.ASSETS, "derived", name + ".png")
    if not os.path.exists(p):
        im = bpy.data.images.load(os.path.join(bl.ASSETS, "hdri", "san_giuseppe_bridge_2k.hdr"))
        W, H = im.size
        a = np.empty(W * H * 4, np.float32)
        im.pixels.foreach_get(a)
        a = a.reshape(H, W, 4)[..., :3]
        t = math.tan(math.radians(fov) / 2)
        X, Y = np.meshgrid(np.linspace(-t, t, w) * w / h, np.linspace(-t, t, h))
        ph = np.arctan2(X, 1.0) + math.radians(az)
        th = np.arctan2(Y, np.hypot(X, 1.0)) + math.radians(el)
        c = a[np.clip(((th / math.pi + 0.5) * H).astype(int), 0, H - 1), ((ph / (2 * math.pi) + 0.5) % 1.0 * W).astype(int)]
        g = float(np.exp(np.log(c.mean(-1) + 1e-4).mean()))
        c = c * 0.20 / g
        c = np.clip(c / (1 + c * 0.8), 0, 1)
        c = (0.75 * c + 0.25 * c.mean(-1, keepdims=True)) ** (1 / 2.2)
        out = bpy.data.images.new(name, w, h)
        out.pixels.foreach_set(np.concatenate([c, np.ones((h, w, 1))], -1).astype(np.float32).ravel())
        out.filepath_raw, out.file_format = p, "PNG"
        out.save()
        bpy.data.images.remove(out)
        bpy.data.images.remove(im)

    def mat(m):
        n = Nodes(m)
        n.bsdf(n.img(p, n.uv(1.0)), 0.35, Specular_IOR_Level=0.3)
    MATS[name] = mat


def framed(F, a, z, name, w=0.52, h=0.735):
    """Black wooden frame, white mount, photograph."""
    e = 0.022
    for q in ((a - w / 2, a + w / 2, z, z + e), (a - w / 2, a + w / 2, z + h - e, z + h), (a - w / 2, a - w / 2 + e, z + e, z + h - e), (a + w / 2 - e, a + w / 2, z + e, z + h - e)):
        F.box(*q, 0.0006, 0.024, "black_wood", r=0.002)
    F.quad(a - w / 2 + e, a + w / 2 - e, z + e, z + h - e, 0.010, "mount")
    x, y = w / 2 - e - 0.055, 0.055 + e
    P = [F.P(a - x, z + y, 0.0104), F.P(a + x, z + y, 0.0104), F.P(a + x, z + h - y, 0.0104), F.P(a - x, z + h - y, 0.0104)]
    F.b.quad(P, name, [(0, 0), (1, 0), (1, 1), (0, 1)], uvoff=False)


def build(coll):
    B = L.LOBBY
    x0, x1, y0, y1, z, h = B["x0"], B["x1"], B["y0"], B["y1"], L.Z2, B["h"]
    P = L.PORTAL
    M = L.MAT
    b = MB(400)
    inside = lambda x, y: M["x0"] < x < M["x1"] and M["y0"] < y < M["y1"]                                 # noqa: E731
    ground.holes(b, [x0, M["x0"], M["x1"], x1 - 0.001], [y0 + 0.001, M["y0"], M["y1"], y1 - 0.001], inside, "terrazzo", z)
    p = np.array([(L.X_WALL + 0.001, P["y0"] + 0.001, z), (x0, P["y0"] + 0.001, z), (x0, P["y1"] - 0.001, z), (L.X_WALL + 0.001, P["y1"] - 0.001, z)])
    b.quad(p, "terrazzo", p[:, :2], uvoff=False)
    b.obj("lobby_floor", coll)
    b = MB(401)
    M = dict(x0=M["x0"] + 0.0006, x1=M["x1"] - 0.0006, y0=M["y0"] + 0.0006, y1=M["y1"] - 0.0006)
    t = 0.004                                                # brass frame, ribbed mat, all flush
    for q in ((M["x0"], M["x0"] + t, M["y0"], M["y1"]), (M["x1"] - t, M["x1"], M["y0"], M["y1"]), (M["x0"] + t, M["x1"] - t, M["y0"], M["y0"] + t), (M["x0"] + t, M["x1"] - t, M["y1"] - t, M["y1"])):
        b.quad([(q[0], q[2], z), (q[1], q[2], z), (q[1], q[3], z), (q[0], q[3], z)], "brass")
    xs = np.arange(M["x0"] + t, M["x1"] - t, 0.0225)
    for i, x in enumerate(xs):
        e = min(x + 0.0225, M["x1"] - t)
        zz = z - 0.0003 if i % 2 else z
        b.quad([(x, M["y0"] + t, zz), (e, M["y0"] + t, zz), (e, M["y1"] - t, zz), (x, M["y1"] - t, zz)], "mat_rib" if i % 2 == 0 else "felt")
    b.obj("lobby_mat", coll)
    # shell
    b = MB(402)
    z += 0.0007
    W = town.Face(b, (x0, y0, 0), (1.0, 0, 0))               # inside of the front wall: a = y - y0
    W.wall(0, y1 - y0, z, z + h, [(P["y0"] - y0, P["y1"] - y0, z, z + P["h"])], "lobby_wall")
    N = town.Face(b, (x0, y1, 0), (0, -1.0, 0))              # a = x - x0
    N.quad(0, x1 - x0, z, z + h, 0, "lobby_wall")
    S = town.Face(b, (x1, y0, 0), (0, 1.0, 0))               # a = x1 - x
    S.quad(0, x1 - x0, z, z + h, 0, "lobby_wall")
    E = town.Face(b, (x1, y1, 0), (-1.0, 0, 0))              # a = y1 - y
    E.quad(0, y1 - y0, z, z + h, 0, "lobby_wall")
    b.quad([(x0, y1, z + h), (x1, y1, z + h), (x1, y0, z + h), (x0, y0, z + h)], "ceiling")
    for F, a0, a1 in ((W, 0.0, P["y0"] - y0 - 0.001), (W, P["y1"] - y0 + 0.001, y1 - y0), (N, 0.013, x1 - x0 - 0.013), (S, 0.013, x1 - x0 - 0.013)):
        F.box(a0, a1, z + 0.0005, z + 0.10, 0.0002, 0.012, "skirting", r=0.003)
    b.obj("lobby_shell", coll)
    z -= 0.0007
    # timber slats behind the desk, lift beside them
    b = MB(403)
    E.b = b
    a0, a1 = y1 + 0.25, y1 - y0 - 0.02
    E.quad(a0, a1, z + 0.02, z + 2.72, 0.004, "felt")
    a = a0
    while a < a1 - 0.03:
        E.box(a, a + 0.030, z + 0.02, z + 2.72, 0.005, 0.042, "oak", r=0.002, tint=float(b.r.uniform(-1, 1)))
        a += 0.046
    town.letters(E, "AUSKUNFT", (a0 + a1) / 2 - 0.3, z + 2.92, 0.17, 0.001, "letters", 0.012, "Poppins-Medium.ttf")
    b.obj("lobby_slats", coll)
    b = MB(404)
    E.b = b
    a = y1 - 1.35                                            # lift, middle at y = 1.35
    w = 1.0
    for q in ((a - w / 2 - 0.09, a - w / 2 - 0.0005), (a + w / 2 + 0.0005, a + w / 2 + 0.09)):
        E.box(*q, z + 0.0005, z + 2.16, 0.001, 0.045, "lift_steel", r=0.003)
    E.box(a - w / 2 - 0.09, a + w / 2 + 0.09, z + 2.1605, z + 2.26, 0.001, 0.045, "lift_steel", r=0.003)
    for s in (-1, 1):
        E.box(min(a, a + s * w / 2) + 0.001, max(a, a + s * w / 2) - 0.001, z + 0.006, z + 2.155, 0.001, 0.018, "lift_steel", r=0.002)
    E.box(a + w / 2 + 0.22, a + w / 2 + 0.30, z + 1.0, z + 1.22, 0.001, 0.010, "lift_steel", r=0.002)
    for i in range(2):
        b.rev([(0.013, 0.0), (0.013, 0.004), (0.011, 0.0055), (0.0001, 0.0055)], "led" if i else "steel", 20, c=E.P(a + w / 2 + 0.26, z + 1.06 + 0.09 * i, 0.0102), R=np.stack([E.u, np.array([0, 0, 1.0]), E.n], 1))
    b.obj("lift", coll)
    # desk
    D = L.DESK
    b = MB(405)
    zt = z + D["h"]
    b.abox(D["x0"], D["x1"], D["y0"], D["y1"], zt - 0.04, zt, "oak_top", r=0.004, grain=1)
    b.abox(D["x0"] + 0.045, D["x1"] - 0.02, D["y0"] + 0.045, D["y1"] - 0.045, z + 0.0005, z + 0.08, "felt", r=0.002)
    n = 4
    for i in range(n):
        a, c = D["y0"] + 0.015 + (D["y1"] - D["y0"] - 0.03) * i / n, D["y0"] + 0.015 + (D["y1"] - D["y0"] - 0.03) * (i + 1) / n
        b.abox(D["x0"] + 0.015, D["x0"] + 0.035, a + 0.0015, c - 0.0015, z + 0.081, zt - 0.0405, "oak", r=0.002, tint=float(b.r.uniform(-1, 1)), grain=2)
    for y, s in ((D["y0"] + 0.015, 1), (D["y1"] - 0.035, 1)):
        b.abox(D["x0"] + 0.0355, D["x1"] - 0.015, y, y + 0.02, z + 0.081, zt - 0.0405, "oak", r=0.002, grain=2)
    b.obj("desk", coll)
    base = [bpy.data.objects["desk"]]
    b = MB(406)                                              # screen on the desk
    b.box((0, 0, 0.004), (0.10, 0.12, 0.004), "black_plastic", r=0.002)
    b.box((0.03, 0, 0.16), (0.009, 0.03, 0.152), "black_plastic", r=0.003)
    b.box((0.012, 0, 0.32), (0.007, 0.27, 0.16), "black_plastic", r=0.003)
    b.box((0.0205, 0, 0.32), (0.001, 0.262, 0.152), "screen", r=0.0)
    me = b.mesh("unit_screen")
    T = tree_of(base)
    put(coll, "desk_screen", me, 24.93, -1.35, zt + 0.02, 0.12, T)
    q = bl.gltf("desk_lamp_arm_01")
    o = next(iter(q.values()))
    v, _ = bl.arrays(o.data)
    lo = v.min(0)
    foot = v[v[:, 2] < lo[2] + 0.02].mean(0)
    bl.move(o.data, bl.EYE, (-foot[0], -foot[1], -lo[2]))
    put(coll, "desk_lamp", o.data, 24.98, -2.75, zt + 0.02, 2.6, T)
    q = bl.gltf("ceramic_vase_01")
    put(coll, "desk_vase", next(iter(q.values())).data, 24.92, -0.86, zt + 0.02, 0.0, T)
    b = MB(407)                                              # leaflets
    for i in range(14):
        b.box((0.002 * math.sin(i * 1.7), 0.002 * math.cos(i * 2.3), 0.0006 + i * 0.0012), (0.105, 0.0745, 0.0005), "paper" if i != 13 else "sign_white", r=0, R=bl.rz(0.02 * math.sin(i * 2.1)))
    put(coll, "desk_leaflets", b.mesh("unit_leaflets"), 24.80, -2.1, zt + 0.01, 0.2, T)
    # shelves along the south wall
    Q = L.SHELF
    b = MB(408)
    r = np.random.default_rng(12)
    d = Q["d"]
    S = town.Face(b, (Q["x1"], y0, 0), (0, 1.0, 0))
    w = Q["x1"] - Q["x0"]
    n = 4
    for i in range(n + 1):
        a = i * (w - 0.025) / n
        S.box(a, a + 0.025, z + 0.0005, z + Q["h"], 0.013, d, "oak", r=0.0015, tint=float(r.uniform(-1, 1)))
    rows = 6
    for j in range(rows + 1):
        zz = z + 0.08 + (Q["h"] - 0.08 - 0.025) * j / rows
        for i in range(n):
            a, c = i * (w - 0.025) / n + 0.0255, (i + 1) * (w - 0.025) / n - 0.0005
            S.box(a, c, zz, zz + 0.022, 0.013, d - 0.002, "oak", r=0.0015, tint=float(r.uniform(-1, 1)))
            if j == rows:
                continue
            k, gap = a + 0.004, float(r.uniform(0.02, 0.45)) * (c - a)
            room = (Q["h"] - 0.08 - 0.025) / rows - 0.022
            while k < c - gap - 0.05:
                bw, bh, bd = float(r.uniform(0.014, 0.046)), float(r.uniform(0.62, 0.93)) * room, float(r.uniform(0.13, 0.17))
                S.box(k, k + bw, zz + 0.0222, zz + 0.0222 + bh, d - 0.02 - bd, d - 0.02 - float(r.uniform(0, 0.012)), "book", r=0.0022, tint=float(r.uniform(0, 1)))
                k += bw + 0.0006
    b.obj("bookshelf", coll)
    # pictures, posters, clock on the north wall
    b = MB(409)
    N.b = b
    poster(N, 1.25, z + 1.15, 0.60, 0.85, "LESEABEND", "Freitag 19 Uhr  Eintritt frei", "poster_a")
    poster(N, 2.05, z + 1.15, 0.60, 0.85, "KINDERBUCH", "Neue Bücher im Herbst", "poster_b")
    b.obj("posters", coll)
    for i, (x, az, el) in enumerate(((23.45, -60, 2), (24.35, 100, 3))):
        photo(f"photo_{i}", az, el, 58)
        b = MB(420 + i)
        N.b = b
        framed(N, x - x0, z + 1.20, f"photo_{i}")
        b.obj(f"picture{i}", coll)
    q = bl.gltf("wall_clock")
    o = bl.join(list(q.values()), "wall_clock")
    v, _ = bl.arrays(o.data)
    o.location = (22.95, y1 - float(v[:, 1].max()) - 0.001, z + 2.35)
    coll.objects.link(o)
    # light: three lines of panels in the ceiling
    for i, x in enumerate((21.6, 23.2, 24.9)):
        b = MB(410 + i)
        b.box((x, -1.2, z + h - 0.0190), (0.075, 2.3, 0.0195), "alu", r=0.002)
        b.quad([(x - 0.065, -3.45, z + h - 0.0392), (x - 0.065, 1.05, z + h - 0.0392), (x + 0.065, 1.05, z + h - 0.0392), (x + 0.065, -3.45, z + h - 0.0392)], "panel_light")
        b.obj(f"ceiling_light{i}", coll)
        a = bpy.data.lights.new(f"lobby_light{i}", "AREA")
        a.shape, a.size, a.size_y, a.energy, a.color = "RECTANGLE", 0.35, 4.6, LIGHT, (1.0, 0.84, 0.66)
        o = bpy.data.objects.new(f"lobby_light{i}", a)
        o.location = (x, -1.2, z + h - 0.06)
        o.visible_camera = False
        o.visible_glossy = False
        coll.objects.link(o)


LIGHT = 85.0
