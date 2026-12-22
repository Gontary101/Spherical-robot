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
    """Ground and polished, dulled where everybody walks (door, desk, lift), black strokes of rubber heels, a cleaner's cloth marks."""
    n = Nodes(m)
    f = bl.tex_files("acg/Terrazzo005_2K")
    v = n.uv(0.55)
    c = n.hsv(n.img(f["color"], v), s=0.6, v=n.ramp(n.noise(0.8, detail=4), 0.3, 0.7, 0.60, 0.70))
    c = n.mix(c, (0.40, 0.385, 0.36), 0.35)
    c = n.mix(c, (1.0, 0.94, 0.84), 1.0, "MULTIPLY")
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    x, y = p.outputs[0], p.outputs[1]

    def lane(x0, y0, x1, y1, w):                              # nearness to the way from one place to another
        ln = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / ln, (y1 - y0) / ln
        dx, dy = n.math("SUBTRACT", x, x0), n.math("SUBTRACT", y, y0)
        across = n.math("ABSOLUTE", n.math("ADD", n.math("MULTIPLY", dx, -uy), n.math("MULTIPLY", dy, ux)))
        along = n.math("ADD", n.math("MULTIPLY", dx, ux), n.math("MULTIPLY", dy, uy))
        ends = n.math("MULTIPLY", n.ramp(along, -0.5, 0.3), n.ramp(along, ln + 0.5, ln - 0.3))
        return n.math("MULTIPLY", n.ramp(across, w, w * 0.25), ends)
    walk = n.math("MAXIMUM", lane(20.3, -1.2, 24.1, -1.9, 0.75), lane(21.9, -1.0, 25.4, 1.3, 0.60))
    cloud = n.noise(2.2, detail=8, rough=0.7)
    dull = n.math("ADD", n.ramp(cloud, 0.40, 0.75, 0.0, 0.55), n.math("MULTIPLY", walk, n.ramp(cloud, 0.3, 0.6, 0.15, 0.60)), clamp=True)
    mop = n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Rotation": (0, 0, 0.5), "Scale": (1.1, 11.0, 1.0)}).outputs[0], 4, 0.6)
    dull = n.math("ADD", dull, n.ramp(mop, 0.45, 0.75, 0.0, 0.25), clamp=True)
    heel = None
    for rot, k in ((0.35, 0.695), (2.2, 0.705)):              # short dark strokes
        q = n.new("ShaderNodeMapping", {"Vector": n.pos(), "Rotation": (0, 0, rot), "Scale": (5.5, 85.0, 1.0)}).outputs[0]
        z = n.ramp(n.noise(1.0, q, 1), k, k + 0.03)
        heel = z if heel is None else n.math("MAXIMUM", heel, z)
    heel = n.math("MULTIPLY", heel, n.math("MULTIPLY_ADD", walk, 0.75, 0.22))
    c = n.mix(c, (0.045, 0.042, 0.040), n.math("MULTIPLY", heel, 0.70))
    edge = n.math("MAXIMUM", n.ramp(y, L.LOBBY["y0"] + 0.35, L.LOBBY["y0"]), n.math("MAXIMUM", n.ramp(y, L.LOBBY["y1"] - 0.30, L.LOBBY["y1"]), n.ramp(x, L.LOBBY["x1"] - 0.25, L.LOBBY["x1"])))
    c = n.mix(c, n.mix(c, (0.50, 0.45, 0.38), 1.0, "MULTIPLY"), n.math("MULTIPLY", n.math("ADD", n.math("MULTIPLY", edge, 0.75), n.math("MULTIPLY", dull, 0.22)), n.ramp(cloud, 0.25, 0.7, 0.5, 1.0)))
    r = n.math("ADD", n.ramp(dull, 0.0, 1.0, 0.055, 0.30), n.math("MULTIPLY", heel, 0.25))
    n.bsdf(c, r, 0.0, n.bump(n.noise(0.9, detail=2), 0.004, 0.12), Specular_IOR_Level=0.55)


def _scuffed(n, k, vec):
    """Wall that people, chairs and trolleys have touched."""
    p = n.new("ShaderNodeSeparateXYZ", {0: n.pos()})
    h = n.math("SUBTRACT", p.outputs[2], L.Z2)
    run = n.math("ADD", p.outputs[0], p.outputs[1])
    low = n.math("MULTIPLY", n.ramp(h, 1.15, 0.75), n.ramp(h, 0.10, 0.25))
    q = n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", run, 3.2), 1: n.math("MULTIPLY", h, 55.0)}).outputs[0]
    stroke = n.math("MULTIPLY", n.ramp(n.noise(1.0, q, 2), 0.67, 0.72), n.ramp(n.noise(0.9, detail=3), 0.46, 0.60))
    soil = n.math("MULTIPLY", n.ramp(n.noise(1.4, detail=6, rough=0.65), 0.45, 0.75), n.ramp(h, 1.7, 0.2, 0.10, 0.50))
    c = n.mix(k["color"], n.mix(k["color"], (0.62, 0.56, 0.47), 1.0, "MULTIPLY"), soil)
    k["color"] = n.mix(c, (0.16, 0.15, 0.14), n.math("MULTIPLY", n.math("MULTIPLY", stroke, low), 0.55))


MATS["terrazzo"] = _terrazzo
plain("mat_rib", (0.030, 0.029, 0.028), 0.95, noise=0.10, scale=12, bump=0.002, bscale=300)
pbr("lobby_wall", "acg/PaintedPlaster017_2K", 2.6, val=1.18, sat=0.3, macro=0.03, nstr=0.5, tone=(1.0, 0.965, 0.90), extra=_scuffed)
plain("ceiling", (0.78, 0.77, 0.74), 0.9, noise=0.02, scale=3)
pbr("oak", "ph/oak_veneer_01_2k", 1.5, val=0.62, sat=0.88, macro=0.05, tintk=0.10, spec=0.45, tone=(1.0, 0.90, 0.78))
pbr("oak_top", "ph/oak_veneer_01_2k", 1.5, val=0.56, sat=0.88, macro=0.05, rough=(0.15, 0.65), spec=0.5, tone=(1.0, 0.90, 0.78))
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
    c = n.img(os.path.join(bl.ASSETS, "derived", "books.png"), n.uv(1.0), ext="EXTEND")
    n.bsdf(n.hsv(c, v=0.80), n.ramp(n.noise(4, detail=0), 0.35, 0.65, 0.35, 0.70), 0.0, Specular_IOR_Level=0.4)


def _pages(m):
    n = Nodes(m)
    s = n.new("ShaderNodeSeparateXYZ", {0: n.new("ShaderNodeUVMap", uv_map="UVMap").outputs[0]})
    q = n.noise(1.0, n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", s.outputs[0], 2600.0)}).outputs[0], 1)
    c = n.hsv((0.60, 0.545, 0.43, 1.0), v=n.math("MULTIPLY_ADD", n.attr("tint"), 0.12, n.ramp(q, 0.3, 0.7, 0.72, 1.05)))
    n.bsdf(c, 0.9, Specular_IOR_Level=0.2)


MATS["book"], MATS["pages"] = _book, _pages


plain("cork", (0.36, 0.22, 0.12), 0.95, noise=0.20, scale=120, bump=0.0008, bscale=260)
plain("tote", (0.50, 0.44, 0.34), 0.95, noise=0.10, scale=10, bump=0.0012, bscale=520)
plain("mug", (0.055, 0.085, 0.12), 0.25, noise=0.05, scale=20, Coat_Weight=0.5)
plain("coffee", (0.030, 0.013, 0.006), 0.08)
plain("note_yellow", (0.78, 0.62, 0.13), 0.8)
bl.glow("exit_green", (0.02, 0.55, 0.16), 2.2)
bl.glow("exit_white", (0.9, 1.0, 0.92), 3.0)


_BOOKS = None


def book(b, o, ax, up, out, k, dep, tint):
    """One book: spine (picture k of the chart, rounded), covers in its colour, pages 3 mm inside them. o = foot of the spine's left edge,
    ax = along the shelf, up, out = towards the reader."""
    global _BOOKS
    if _BOOKS is None:
        import json
        _BOOKS = json.load(open(os.path.join(bl.ASSETS, "derived", "books.json")))
    u0, u1, v0, v1, t, h, hard = _BOOKS[k % len(_BOOKS)]
    P = lambda a, z, d: o + a * ax + z * up + d * out                                                      # noqa: E731
    e = 0.0032 if hard else 0.0002
    c = 0.0024 if hard else 0.0005
    q = np.linspace(-1, 1, 7)
    bulge = (0.0045 if hard else 0.0012) * min(1.0, t / 0.025)
    G = np.array([[P((x + 1) / 2 * t, z, -bulge * x * x) for z in (0.0, h)] for x in q])
    N = np.array([[bl.unit(out + 0.75 * bulge / 0.0045 * x * ax)] * 2 for x in q])
    U = np.array([[(u0 + (x + 1) / 2 * (u1 - u0), v) for v in (v0, v1)] for x in q])
    f = np.array([[i * 2, (i + 1) * 2, (i + 1) * 2 + 1, i * 2 + 1] for i in range(6)])
    b.raw(G.reshape(-1, 3), f, "book", U.reshape(-1, 2), N.reshape(-1, 3), 0.0, uvoff=False)
    uc = [(u0 + 0.12 * (u1 - u0), v0 + 0.45 * (v1 - v0)), (u0 + 0.12 * (u1 - u0), v0 + 0.55 * (v1 - v0))]
    for a0, a1 in ((0.0, c), (t - c, t)):                      # the two covers
        V = np.array([P(a, z, d) for d in (-bulge, -dep) for z in (0.0, h) for a in (a0, a1)])
        F = np.array([[0, 2, 6, 4], [1, 5, 7, 3], [2, 3, 7, 6], [4, 6, 7, 5], [0, 4, 5, 1]])
        for g in F:
            n = bl.unit(np.cross(V[g[1]] - V[g[0]], V[g[2]] - V[g[0]]))
            m = V[g].mean(0) - V.mean(0)
            g = g if n @ m > 0 else g[::-1]
            b.raw(V[g], np.array([[0, 1, 2, 3]]), "book", [uc[0], uc[0], uc[1], uc[1]], np.tile(n if n @ m > 0 else -n, (4, 1)), 0.0, uvoff=False)
    b.quad([P(c, h - e, -bulge - 0.001), P(t - c, h - e, -bulge - 0.001), P(t - c, h - e, -dep + e), P(c, h - e, -dep + e)], "pages", [(0, 0), (t, 0), (t, 0.1), (0, 0.1)], tint)
    b.quad([P(c, e, -dep + e), P(t - c, e, -dep + e), P(t - c, h - e, -dep + e), P(c, h - e, -dep + e)][::-1], "pages", [(0, 0), (t, 0), (t, 0.1), (0, 0.1)], tint)
    return t, h


def shelve(b, S, a, c, z, room, depth, r):
    """Fill one compartment as readers leave it: rows with gaps, the last book leaning, a few lying flat, some pushed in too far."""
    import json
    global _BOOKS
    if _BOOKS is None:
        _BOOKS = json.load(open(os.path.join(bl.ASSETS, "derived", "books.json")))
    fit = [i for i, q in enumerate(_BOOKS) if q[5] < room - 0.006]
    ax, up, out = S.u, np.array([0, 0, 1.0]), S.n
    size = r.choice([0.19, 0.21, 0.23, 0.25])                  # neighbours are of a kind
    fit = sorted(fit, key=lambda i: abs(_BOOKS[i][5] - size) + 0.03 * r.random())[:70]
    k, end = a + 0.003, a + (c - a) * float(np.clip(r.normal(0.80, 0.18), 0.30, 1.0))
    front = depth - 0.030
    last, hl = 0, 0.0
    if r.random() < 0.16:                                     # a small pile at the end
        end = min(end, c - 0.30)
    while True:
        i = int(r.choice(fit))
        t, h = _BOOKS[i][4], _BOOKS[i][5]
        if k + t > end:
            break
        d = front - float(np.clip(abs(r.normal(0, 0.007)), 0, 0.02)) - (float(r.uniform(0.02, 0.06)) if r.random() < 0.05 else 0.0)
        book(b, S.P(k, z, d), ax, up, out, i, min(float(r.uniform(0.62, 0.72)) * h, d - 0.020), float(r.normal(0, 1)))
        k += t + float(abs(r.normal(0, 0.0004))) + 0.0002
        hl = h
        last += 1
    if last and c - k > 0.13:
        i = int(r.choice(fit))
        t, h = _BOOKS[i][4], _BOOKS[i][5]
        th = math.radians(float(r.uniform(7, 17)))
        if h * math.cos(th) <= hl and k + h * math.sin(th) + t < c - 0.004:     # stands on its lower left edge, its upper left edge against the neighbour
            o = S.P(k + h * math.sin(th) + 0.0003, z, front - 0.004)
            A, B = ax * math.cos(th) + up * math.sin(th), up * math.cos(th) - ax * math.sin(th)
            book(b, o, A, B, out, i, min(0.67 * h, depth - 0.055), float(r.normal(0, 1)))
            k += h * math.sin(th) + t * math.cos(th) + 0.01
    if c - k > 0.29:                                          # lying: spine to the front, the head to the left
        y = z
        for _ in range(int(r.integers(1, 5))):
            i = int(r.choice(fit))
            t, h = _BOOKS[i][4], _BOOKS[i][5]
            x = k + 0.012 + float(r.uniform(0, max(0.0, c - k - 0.03 - h)))
            book(b, S.P(x + h, y, front - float(r.uniform(0.0, 0.02))), up, -ax, out, i, min(0.66 * h, depth - 0.06), float(r.normal(0, 1)))
            y += t + 0.0003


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
    S = S_ = town.Face(b, (x1, y0, 0), (0, 1.0, 0))          # a = x1 - x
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
        b.abox(D["x0"] + 0.015, D["x0"] + 0.035, a + 0.0015, c - 0.0015, z + 0.081, zt - 0.0405, "oak", r=0.002, tint=float(b.r.uniform(-1.6, 1.6)))
    for y, s in ((D["y0"] + 0.015, 1), (D["y1"] - 0.035, 1)):
        b.abox(D["x0"] + 0.0355, D["x1"] - 0.015, y, y + 0.02, z + 0.081, zt - 0.0405, "oak", r=0.002)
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
    clutter(coll, zt, T)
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
            shelve(b, S, a, c, zz + 0.0222, (Q["h"] - 0.08 - 0.025) / rows - 0.022, d, np.random.default_rng(700 + 10 * j + i))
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
    fittings(coll, W, N, S_, E, z, h)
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


def pile(coll, name, x, y, z, yaw, n, k0, base):
    """A few books one on the other, not quite square."""
    r = np.random.default_rng(k0)
    b = MB(434)
    zz = 0.0
    for i in range(n):
        a = float(r.normal(0, 0.12))
        e, f = np.array([math.cos(a), math.sin(a), 0]), np.array([math.sin(a), -math.cos(a), 0])
        t, h = book(b, np.array([0, 0, zz]) - 0.11 * e + 0.07 * f, np.array([0, 0, 1.0]), e, f, k0 + 7 * i, 0.15, 0.0)
        zz += t + 0.0003
    put(coll, name, b.mesh("unit_" + name), x, y, z + 0.02, yaw, base)


def low_table(coll):
    """Reading matter on the table between the armchairs (after the furniture is set down)."""
    T = tree_of([bpy.data.objects["coffeetable0"]])
    z = L.Z2 + 0.6
    pile(coll, "coffeetable0_books0", 22.12, -3.78, z, 0.5, 2, 87, T)
    pile(coll, "coffeetable0_books1", 22.42, -4.02, z, 2.9, 1, 140, T)


def clutter(coll, zt, T):
    """What lies on the desk and on the low table (each thing also a collision shape, see build_scene.dressing)."""
    r = np.random.default_rng(77)
    b = MB(430)                                               # keyboard
    b.box((0, 0, 0.006), (0.062, 0.205, 0.006), "black_plastic", r=0.003)
    for i in range(5):
        for j in range(14):
            b.box((-0.044 + i * 0.022, -0.185 + j * 0.0285, 0.0142), (0.0088, 0.0118, 0.0021), "black_plastic" if (i, j) != (0, 0) else "steel_paint", r=0.0015, tint=float(r.normal(0, 1)))
    put(coll, "desk_keyboard", b.mesh("unit_keyboard"), 25.13, -1.36, zt + 0.02, 0.06, T)
    b = MB(431)
    y = np.linspace(-1, 1, 11)
    X, Y = np.meshgrid(y, y, indexing="ij")
    R = np.maximum(0, 1 - (np.abs(X) ** 2.6 + np.abs(Y) ** 2.6))
    b.sheet(np.stack([X * 0.052, Y * 0.031, 0.0005 + 0.034 * R ** 0.42 * (1 + 0.15 * X)], -1), "black_plastic")
    put(coll, "desk_mouse", b.mesh("unit_mouse"), 25.12, -1.06, zt + 0.02, 0.2, T)
    b = MB(432)                                               # mug, half full
    b.rev([(0.0001, 0.0002), (0.031, 0.0002), (0.0385, 0.004), (0.041, 0.012), (0.041, 0.092), (0.0402, 0.0935), (0.0385, 0.0930), (0.0380, 0.090), (0.0375, 0.012), (0.0001, 0.008)], "mug", 32)
    b.rev([(0.0378, 0.058), (0.0001, 0.0585)], "coffee", 32)
    a = np.linspace(-1.35, 1.35, 14)
    b.tube(np.stack([0.040 + 0.029 * np.cos(a), 0 * a, 0.050 + 0.030 * np.sin(a)], 1), 0.0047, "mug", 10)
    put(coll, "desk_mug", b.mesh("unit_mug"), 24.86, -1.74, zt + 0.02, 1.9, T)
    b = MB(433)                                               # a pile of forms and returned books
    for i in range(22):
        b.box((float(r.normal(0, 0.0025)), float(r.normal(0, 0.0025)), 0.0004 + i * 0.00075), (0.1485, 0.105, 0.00033), "paper", r=0, R=bl.rz(float(r.normal(0, 0.03))), tint=float(r.normal(0, 1)))
    b.box((0.05, 0.02, 0.0215 - 0.0035), (0.038, 0.038, 0.0012), "note_yellow", r=0, R=bl.rz(0.2))
    put(coll, "desk_forms", b.mesh("unit_forms"), 25.08, -2.35, zt + 0.02, 0.12, T)
    pile(coll, "desk_books0", 24.86, -2.44, zt, 1.75, 4, 31, T)
    b = MB(440)                                               # cloth bag, half full, against the front of the desk
    U, V = np.meshgrid(np.linspace(-1, 1, 25), np.linspace(0, 1, 21), indexing="ij")
    f = r.uniform(0, 6.28, 6)
    fold = 0.006 * np.sin(U * 7 + f[0] + 3 * V) + 0.005 * np.sin(U * 13 + f[1] - 5 * V) * V + 0.004 * np.sin(V * 16 + f[2] + 2 * U) * (1 - V)
    body = (1 - np.abs(U) ** 2.8) ** 0.5 * (0.085 * np.sin(np.clip(V * 1.05 + 0.16, 0, 1) * math.pi) ** 0.55 * (1 - 0.72 * V ** 2.2))
    lean = 0.070 * V ** 1.4
    half = 0.17 + 0.012 * np.sin(V * 5 + f[3])
    H = 0.36 * V - 0.030 * V * np.abs(np.sin(U * 2.2 + f[4])) * (V > 0.5)
    for s in (-1, 1):
        b.sheet(np.stack([s * (body + fold * (np.abs(U) < 0.98)) - 0.0 + lean, U * half, H + 0.001], -1), "tote", np.stack([U * 0.2, V * 0.36 + s], -1), flip=s < 0)
    for s in (-1, 1):
        a = np.linspace(0, math.pi, 15)
        b.tube(np.stack([lean[0, -1] + s * (0.012 + 0.030 * np.sin(a)), 0.075 * np.cos(a) + 0.01 * s, 0.350 + 0.055 * np.sin(a) * (1.0 if s > 0 else 0.45)], 1), 0.0042, "tote", 6)
    lob = tree_of([bpy.data.objects["lobby_floor"]])
    put(coll, "desk_bag", b.mesh("unit_bag"), 24.44, -0.98, L.Z2 + 0.02, 0.04, lob)


def fittings(coll, W, N, S, E, z, h):
    """What every public room has on its walls: switches, sockets, notice board, exit sign, a thermostat, cables in clips."""
    b = MB(450)
    r = np.random.default_rng(78)
    for F in (W, N, S, E):
        F.b = b

    def plate(F, a, zz, n=1, kind="socket"):
        F.box(a - 0.0405, a + 0.0405 + 0.071 * (n - 1), zz - 0.0405, zz + 0.0405, 0.0004, 0.009, "enamel_white", r=0.004)
        for i in range(n):
            c = a + 0.071 * i
            if kind == "switch":
                F.box(c - 0.029, c + 0.029, zz - 0.029, zz + 0.029, 0.0092, 0.0125, "enamel_white", r=0.003)
            else:
                b.rev([(0.0215, 0.0092), (0.0195, 0.0092), (0.0190, 0.0010), (0.0001, 0.0010)], "sign_white", 24, c=F.P(c, zz, 0.0002), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
                for s in (-1, 1):
                    b.rev([(0.0024, 0.0014), (0.0001, 0.0014)], "ink", 8, c=F.P(c + s * 0.0095, zz, 0.0002), R=np.stack([F.u, np.array([0, 0, 1.0]), F.n], 1))
    x0, x1, y0, y1 = (L.LOBBY[k] for k in ("x0", "x1", "y0", "y1"))
    plate(W, L.PORTAL["y1"] - y0 + 0.35, z + 1.10, 3, "switch")
    plate(N, 0.55, z + 0.32, 2)
    plate(N, 4.75, z + 0.32, 1)
    plate(S, 0.28, z + 0.32, 2)
    plate(E, y1 - 2.28, z + 1.10, 1, "switch")
    N.box(5.35, 5.43, z + 1.42, z + 1.54, 0.0004, 0.022, "enamel_white", r=0.004)
    # notice board between door and corner
    a0, zz = L.PORTAL["y1"] - y0 + 0.75, z + 1.05
    W.box(a0, a0 + 0.95, zz, zz + 0.70, 0.0004, 0.010, "cork", r=0.001)
    for q in ((a0 - 0.018, a0 - 0.0002, zz - 0.018, zz + 0.718), (a0 + 0.9502, a0 + 0.968, zz - 0.018, zz + 0.718), (a0, a0 + 0.95, zz - 0.018, zz - 0.0002), (a0, a0 + 0.95, zz + 0.7002, zz + 0.718)):
        W.box(*q, 0.0004, 0.016, "oak", r=0.002)
    for i, (x, y, w, q, m) in enumerate(((0.14, 0.50, 0.21, 0.297, "receipt"), (0.40, 0.52, 0.148, 0.21, "paper"), (0.62, 0.42, 0.21, 0.297, "sign_white"), (0.83, 0.55, 0.105, 0.148, "note_yellow"), (0.33, 0.20, 0.21, 0.148, "paper"), (0.14, 0.15, 0.148, 0.21, "poster_a"), (0.80, 0.24, 0.148, 0.21, "receipt"), (0.60, 0.13, 0.10, 0.10, "note_yellow"))):
        t = float(r.normal(0, 0.035))
        R = W.R @ bl.ry(t)
        g = np.array([[(u, 0.0, v) for v in (-0.5, 0, 0.5)] for u in (-0.5, -0.25, 0, 0.25, 0.5)]) * (w, 1, q)
        g[..., 1] = -0.0112 - 0.0006 * i - 0.012 * np.clip(-g[..., 2] / q, 0, 1) ** 2 * r.uniform(0.2, 1.0)       # curls at the foot
        b.sheet(g @ R.T + W.P(a0 + x, zz + y, 0.0), m, g[..., [0, 2]], uvoff=False)
        b.rev([(0.0055, 0), (0.0055, 0.004), (0.004, 0.007), (0.0001, 0.0075)], str(r.choice(["sign_red", "sign_blue", "enamel_white"])), 12, c=W.P(a0 + x, zz + y + q * 0.44, 0.0125 + 0.0006 * i), R=np.stack([W.u, np.array([0, 0, 1.0]), W.n], 1))
    town.letters(W, "AUSHANG", a0 + 0.475, zz + 0.79, 0.055, 0.0004, "letters", 0.002, "Poppins-Medium.ttf")
    # exit sign over the entrance, seen from inside: figure, door and arrow
    a, zz = (L.PORTAL["y0"] + L.PORTAL["y1"]) / 2 - y0, z + L.PORTAL["h"] + 0.16
    W.box(a - 0.17, a + 0.17, zz, zz + 0.17, 0.0004, 0.045, "enamel_white", r=0.004)
    W.quad(a - 0.16, a + 0.16, zz + 0.01, zz + 0.16, 0.0455, "exit_green")
    for q in ((0.055, 0.115, 0.025, 0.145),):
        W.quad(a + q[0], a + q[1], zz + q[2], zz + q[3], 0.0459, "exit_white")
    P = lambda u, v: W.P(a + u, zz + v, 0.0459)                                                           # noqa: E731
    for t in (((-0.12, 0.085), (-0.075, 0.125), (-0.075, 0.045)), ((-0.075, 0.098), (-0.075, 0.072), (-0.035, 0.072)), ((-0.075, 0.098), (-0.035, 0.072), (-0.035, 0.098))):
        v = np.array([P(*q) for q in t])
        n = np.cross(v[1] - v[0], v[2] - v[0])
        b.raw(v if n @ W.n > 0 else v[::-1], np.array([[0, 1, 2]]), "exit_white", None, None, uvoff=False)
    # cable of the desk: along the skirting to the socket
    town.cable(S, [(0.30, z + 0.30), (0.30, z + 0.125), (0.62, z + 0.125)], r, 0.0035)
    b.obj("lobby_fittings", coll)


LIGHT = 92.0
