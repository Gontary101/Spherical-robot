"""Blender helpers of the world builder: mesh accumulator, primitives with rounded edges, materials from scanned textures."""
import glob
import math
import os

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, "assets")
FONTS = os.path.join(HERE, "..", "..", "..", "render", "fonts")
EYE = np.eye(3)


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def unit(v):
    v = np.asarray(v, float)
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


class MB:
    """Collects parts of one object. Vertices are split where normals or uv break, so everything is stored per vertex.
    uv is in metres (materials know the size of their texture)."""

    def __init__(self, seed=0):
        self.V, self.N, self.UV, self.T, self.F, self.M = [], [], [], [], [], []
        self.X = {}                                          # further numbers per corner: name -> [(first corner, values)], 0 elsewhere
        self.n = 0
        self.mats = []
        self.r = np.random.default_rng(seed + 77)

    def slot(self, m):
        if m not in self.mats:
            self.mats.append(m)
        return self.mats.index(m)

    def raw(self, v, f, mat, uv=None, n=None, tint=0.0, uvoff=True, extra=None):
        """f: list of index arrays (k x 3 or k x 4), or one array."""
        v = np.asarray(v, float).reshape(-1, 3)
        f = [np.asarray(a, np.int64) for a in (f if isinstance(f, list) else [f]) if len(a)]
        if n is None:
            n = np.zeros_like(v)
            for a in f:
                fn = np.cross(v[a[:, 1]] - v[a[:, 0]], v[a[:, 2]] - v[a[:, 0]])
                if a.shape[1] == 4:
                    fn = fn + np.cross(v[a[:, 2]] - v[a[:, 0]], v[a[:, 3]] - v[a[:, 0]])
                for k in range(a.shape[1]):
                    np.add.at(n, a[:, k], fn)
            n = unit(n)
        uv = np.zeros((len(v), 2)) if uv is None else np.asarray(uv, float).reshape(-1, 2)
        if uvoff is True:
            uv = uv + self.r.uniform(0, 7, 2)
        self.V.append(v)
        self.N.append(np.asarray(n, float).reshape(-1, 3))
        self.UV.append(uv)
        self.T.append(np.broadcast_to(np.asarray(tint, float), (len(v),)).copy())
        for k, a in (extra or {}).items():
            self.X.setdefault(k, []).append((self.n, np.asarray(a, float).ravel()))
        s = self.slot(mat)
        for a in f:
            self.F.append(a + self.n)
            self.M.append(np.full(len(a), s))
        self.n += len(v)

    def box(self, c, h, mat, r=0.002, R=EYE, tint=0.0, grain=None, uvoff=True):
        """Rounded box: every big face keeps its own flat normal, the edge strip blends between them."""
        c, h = np.asarray(c, float), np.asarray(h, float)
        r = min(r, 0.45 * float(h.min()))
        V, N, UV, idx = [], [], [], {}
        for ax in range(3):
            a, b = [k for k in range(3) if k != ax]
            for s in (-1, 1):
                for i, (sa, sb) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
                    p = np.zeros(3)
                    p[ax], p[a], p[b] = s * h[ax], sa * (h[a] - r), sb * (h[b] - r)
                    idx[(ax, s, sa, sb)] = len(V)
                    V.append(p)
                    n = np.zeros(3)
                    n[ax] = s
                    N.append(n)
                    u = (p[b], p[a]) if (grain == a or (grain is None and ax == 2)) else (p[a], p[b])
                    UV.append((u[0] + 0.37 * ax + s, u[1] + 0.61 * ax))
        F4, F3 = [], []

        def q(ids):
            P = [V[i] for i in ids]
            nn = np.cross(P[1] - P[0], P[2] - P[0])
            m = sum(P)
            (F4 if len(ids) == 4 else F3).append(ids if nn @ m > 0 else ids[::-1])
        for ax in range(3):
            for s in (-1, 1):
                q([idx[(ax, s, -1, -1)], idx[(ax, s, 1, -1)], idx[(ax, s, 1, 1)], idx[(ax, s, -1, 1)]])

        def vid(ax, sg):                                  # vertex of face `ax` at the corner with signs sg
            a, b = [k for k in range(3) if k != ax]
            return idx[(ax, sg[ax], sg[a], sg[b])]
        if r > 0:
            for ax in range(3):                           # edges along ax
                a, b = [k for k in range(3) if k != ax]
                for sa in (-1, 1):
                    for sb in (-1, 1):
                        g = [0, 0, 0]
                        g[a], g[b] = sa, sb
                        g0, g1 = list(g), list(g)
                        g0[ax], g1[ax] = -1, 1
                        q([vid(a, g0), vid(a, g1), vid(b, g1), vid(b, g0)])
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        q([vid(k, (sx, sy, sz)) for k in range(3)])
        R = np.asarray(R)
        self.raw(np.array(V) @ R.T + c, [np.array(F4)] + ([np.array(F3)] if F3 else []), mat, UV, np.array(N) @ R.T, tint, uvoff)

    def abox(self, x0, x1, y0, y1, z0, z1, mat, r=0.002, **k):
        self.box(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2), mat, r, **k)

    def tube(self, P, r, mat, seg=12, caps=True, closed=False, tint=0.0):
        """Round bar along a polyline; r may vary along it."""
        P = np.asarray(P, float)
        n = len(P)
        r = np.broadcast_to(np.asarray(r, float), (n,))
        T = unit(np.roll(P, -1, 0) - np.roll(P, 1, 0)) if closed else unit(np.gradient(P, axis=0))
        u = np.cross(T[0], (0, 0, 1) if abs(T[0][2]) < 0.9 else (1, 0, 0))
        A = []
        for t in T:
            u = unit(u - t * (u @ t))
            A.append((u, np.cross(t, u)))
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
        a = np.linspace(0, 2 * math.pi, seg + 1)
        m = n + (1 if closed else 0)
        V = np.array([[P[i % n] + r[i % n] * (math.cos(x) * A[i % n][0] + math.sin(x) * A[i % n][1]) for x in a] for i in range(m)])
        N = np.array([[math.cos(x) * A[i % n][0] + math.sin(x) * A[i % n][1] for x in a] for i in range(m)])
        UV = np.array([[(x * r[i % n], s[i % n]) for x in a] for i in range(m)])
        i, j = np.meshgrid(np.arange(m - 1), np.arange(seg), indexing="ij")
        k = seg + 1
        f = np.stack([i * k + j, i * k + j + 1, (i + 1) * k + j + 1, (i + 1) * k + j], -1).reshape(-1, 4)
        self.raw(V, f, mat, UV, N, tint)
        if caps and not closed:
            for i, sg in ((0, -1), (n - 1, 1)):
                ring = V[i][:-1]
                if r[i] < 1e-4:
                    continue
                f = np.array([[0, 1 + (q if sg > 0 else (q + 1) % seg), 1 + ((q + 1) % seg if sg > 0 else q)] for q in range(seg)])
                self.raw(np.vstack([P[i], ring]), f, mat, np.zeros((seg + 1, 2)), np.tile(sg * T[i], (seg + 1, 1)), tint)

    def rev(self, prof, mat, seg=32, c=(0, 0, 0), R=EYE, crease=30, a0=0.0, a1=2 * math.pi, tint=0.0):
        """Surface of revolution about z; prof: [(r, z)] or [(r, z, mat)] (material of the segment that starts there), outside to the
        right when walking it (z up). Corners sharper than `crease` stay sharp."""
        pr = np.array([p[:2] for p in prof], float)
        d = unit(np.diff(pr, axis=0))
        nn = np.stack([d[:, 1], -d[:, 0]], 1)
        a = np.linspace(a0, a1, seg + 1)
        ca, sa = np.cos(a), np.sin(a)
        ln = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pr, axis=0), axis=1))])
        for i in range(len(d)):
            m = prof[i][2] if len(prof[i]) > 2 else mat
            e = []
            for j, o in ((i, i - 1), (i + 1, i + 1)):
                n = nn[i]
                if 0 <= o < len(d) and nn[i] @ nn[o] > math.cos(math.radians(crease)):
                    n = unit(nn[i] + nn[o])
                e.append((pr[j], n, ln[j]))
            V = np.array([[(p[0] * x, p[0] * y, p[1]) for x, y in zip(ca, sa)] for p, n, _ in e])
            N = np.array([[(n[0] * x, n[0] * y, n[1]) for x, y in zip(ca, sa)] for p, n, _ in e])
            UV = np.array([[(t * max(pr[i][0], pr[i + 1][0]), s) for t in a] for _, _, s in e])
            k = seg + 1
            j = np.arange(seg)
            f = np.stack([j, j + 1, k + j + 1, k + j], 1)
            self.raw(V.reshape(-1, 3) @ np.asarray(R).T + np.asarray(c, float), f, m, UV, N.reshape(-1, 3) @ np.asarray(R).T, tint, uvoff=False)

    def sheet(self, P, mat, uv=None, flip=False, tint=0.0, uvoff=True):
        """Grid of points nu x nv x 3."""
        P = np.asarray(P, float)
        a, b = P.shape[:2]
        n = unit(np.cross(np.gradient(P, axis=0), np.gradient(P, axis=1)))
        i, j = np.meshgrid(np.arange(a - 1), np.arange(b - 1), indexing="ij")
        f = np.stack([i * b + j, (i + 1) * b + j, (i + 1) * b + j + 1, i * b + j + 1], -1).reshape(-1, 4)
        if flip:
            n, f = -n, f[:, ::-1]
        if uv is None:
            du = np.concatenate([np.zeros((1, b)), np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=2), 0)])
            dv = np.concatenate([np.zeros((a, 1)), np.cumsum(np.linalg.norm(np.diff(P, axis=1), axis=2), 1)], 1)
            uv = np.stack([du, dv], -1)
        self.raw(P, f, mat, uv, n, tint, uvoff)

    def quad(self, p, mat, uv=None, tint=0.0, uvoff=True):
        p = np.asarray(p, float)
        if uv is None:
            e = unit(p[1] - p[0])
            g = unit((p[3] - p[0]) - e * ((p[3] - p[0]) @ e))
            uv = np.stack([(p - p[0]) @ e, (p - p[0]) @ g], 1)
        self.raw(p, np.array([[0, 1, 2, 3]]), mat, uv, np.tile(unit(np.cross(p[1] - p[0], p[3] - p[0])), (4, 1)), tint, uvoff)

    def extrude(self, prof, p0, p1, up, mat, caps=True, tint=0.0):
        """Profile [(out, up)] swept from p0 to p1; out = direction (p1 - p0) x up. Walk it so that the outside is on the right."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        t, up = unit(p1 - p0), unit(up)
        out = np.cross(t, up)
        L = float(np.linalg.norm(p1 - p0))
        s = 0.0
        for (a, b), (c, d) in zip(prof[:-1], prof[1:]):
            q = [p0 + a * out + b * up, p1 + a * out + b * up, p1 + c * out + d * up, p0 + c * out + d * up]
            e = math.hypot(c - a, d - b)
            if e < 1e-9:
                continue
            self.quad(q[::-1], mat, [(0, s + e), (L, s + e), (L, s), (0, s)], tint)
            s += e
        if caps:
            for p, sg in ((p0, -1), (p1, 1)):
                pts = np.array([p + a * out + b * up for a, b in prof])
                m = pts.mean(0)
                k = len(pts)
                f = np.array([[0, 1 + i, 1 + (i + 1) % k] for i in range(k)])
                v = np.vstack([m, pts])
                fn = np.cross(v[f[0][1]] - v[0], v[f[0][2]] - v[0])
                if fn @ (sg * t) < 0:
                    f = f[:, ::-1]
                self.raw(v, f, mat, np.vstack([[0, 0], [(a, b) for a, b in prof]]), np.tile(sg * t, (k + 1, 1)), tint)

    def merge(self, o, R=EYE, c=(0, 0, 0)):
        """Another MB's content, moved."""
        R = np.asarray(R)
        for v, n, uv, t in zip(o.V, o.N, o.UV, o.T):
            self.V.append(v @ R.T + np.asarray(c, float))
            self.N.append(n @ R.T)
            self.UV.append(uv)
            self.T.append(t)
        lut = np.array([self.slot(m) for m in o.mats])
        for f, m in zip(o.F, o.M):
            self.F.append(f + self.n)
            self.M.append(lut[m])
        self.n += o.n

    def seat(self, groups, under=None, reach=0.012, near=0.0005, heap=False):
        """Loose pieces (groups: ranges (i, j) of self.V) that lie on the others and on the BVH tree `under`. Whoever hangs in the air, because he was laid down
        with a simpler body than he shows, goes straight down until he touches. heap: it does not count that he touches one who lies higher."""
        from mathutils import Vector
        from mathutils.bvhtree import BVHTree
        start = np.cumsum([0] + [len(v) for v in self.V])
        tri = np.concatenate([q[:, k] for q in self.F for k in ((0, 1, 2), (0, 2, 3))[:q.shape[1] - 2]])
        V, level = np.concatenate(self.V), np.full(self.n, -1e9)               # how high the middle of every piece lies; what is no loose piece carries all
        for i, j in groups:
            level[start[i]:start[j]] = V[start[i]:start[j], 2].mean()
        down, moved = Vector((0, 0, -1)), 0
        tree = lambda p, t: [BVHTree.FromPolygons(p.tolist(), t.tolist(), all_triangles=True)] if len(t) else []            # noqa: E731
        for i, j in sorted(groups, key=lambda g: level[start[g[0]]]):
            a, e = start[i], start[j]
            own = (tri[:, 0] >= a) & (tri[:, 0] < e)
            lo, hi = V[a:e].min(0) - reach, V[a:e].max(0) + 0.002
            o = tri[~own & (V[tri].min(1) < hi).all(1) & (V[tri].max(1) > lo).all(1)]
            u, o = np.unique(o, return_inverse=True)
            p, o, t = V[u], o.reshape(-1, 3), tri[own] - a
            low = level[u[o[:, 0]]] < (level[a] if heap else 1e9)
            below, beside = tree(p, o[low]) + ([under] if under else []), tree(p, o[~low])
            p = np.unique(p[np.unique(o[low])], axis=0) if low.any() else p[:0]
            p = p[((p > lo) & (p < hi)).all(1)]
            own = np.unique(V[a:e], axis=0, return_index=True)[1]              # corners that several faces share, once

            def hang(w):                                      # distance to what lies lower, how far it is down to it, contacts with the rest
                me = tree(w, t)[0]
                d, h, c = 1.0, 1.0, sum(len(me.overlap(T)) for T in beside)
                for T in below:
                    if me.overlap(T):
                        return 0.0, 0.0, c
                    for q in w[own]:
                        n = T.find_nearest(Vector(q), reach)
                        d = min(d, n[3]) if n[0] is not None else d
                        n = T.ray_cast(Vector(q), down, reach)
                        h = min(h, n[3]) if n[0] is not None else h
                for q in p:
                    n = me.find_nearest(Vector(q), reach)
                    d = min(d, n[3]) if n[0] is not None else d
                    n = me.ray_cast(Vector(q), -down, reach)
                    h = min(h, n[3]) if n[0] is not None else h
                return d, h, c
            d, h, c = hang(V[a:e])
            if d < near or h > reach:
                continue
            h -= 1e-4
            while h > 0:
                d, _, k = hang(V[a:e] - (0, 0, h))
                if d > 0 and k <= c:
                    break
                h -= 2e-4                                     # edge upon edge: the rays pass by
            V[a:e, 2] -= max(h, 0.0)
            moved += h > 0
        self.V = [V[a:e] for a, e in zip(start[:-1], start[1:])]
        return moved

    def mesh(self, name):
        V, N, UV, T = (np.concatenate(a) for a in (self.V, self.N, self.UV, self.T))
        me = bpy.data.meshes.new(name)
        me.vertices.add(len(V))
        me.vertices.foreach_set("co", V.astype(np.float32).ravel())
        loops = np.concatenate([f.ravel() for f in self.F])
        size = np.concatenate([np.full(len(f), f.shape[1]) for f in self.F])
        me.loops.add(len(loops))
        me.loops.foreach_set("vertex_index", loops.astype(np.int32))
        me.polygons.add(len(size))
        me.polygons.foreach_set("loop_start", np.concatenate([[0], np.cumsum(size)[:-1]]).astype(np.int32))
        me.polygons.foreach_set("material_index", np.concatenate(self.M).astype(np.int32))
        me.polygons.foreach_set("use_smooth", np.ones(len(size), bool))
        uv = me.uv_layers.new(name="UVMap")
        uv.data.foreach_set("uv", UV[loops].astype(np.float32).ravel())
        at = me.attributes.new("tint", "FLOAT", "POINT")
        at.data.foreach_set("value", T.astype(np.float32))
        for k, parts in self.X.items():
            a = np.zeros(len(V), np.float32)
            for i, q in parts:
                a[i:i + len(q)] = q
            me.attributes.new(k, "FLOAT", "POINT").data.foreach_set("value", a)
        me.update(calc_edges=True)
        me.normals_split_custom_set_from_vertices(N.astype(np.float32))
        for m in self.mats:
            me.materials.append(mat(m))
        return me

    def obj(self, name, coll, loc=(0, 0, 0), yaw=0.0):
        o = bpy.data.objects.new(name, self.mesh(name))
        o.location = loc
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        coll.objects.link(o)
        return o


# ------------------------------------------------------------------ materials
MATS = {}                                                   # name -> function that builds it


def mat(name):
    m = bpy.data.materials.get(name)
    if m is None:
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        if name not in MATS:
            raise KeyError("material " + name)
        MATS[name](m)
        if name.startswith(FAR):
            air(m)
    return m


AIR = os.path.join(ASSETS, "derived", "air.exr")            # colour of the sky above the horizon, all round (build_scene.sky)
SIGHT = 2500.0                                              # metres after which 63 % of the light one sees comes from the air (washed clean by the rain)
FAR = ("pl_", "pls_", "window", "roof", "frame_", "shutter_", "trim", "plinth", "ashlar", "brick", "leaf_tree", "bark", "wall_old", "coping", "zinc", "copper", "lawn", "asphalt", "awning", "far_", "pave", "kerbstone", "setts")


def air(m):
    """Aerial perspective without a volume: what the camera sees fades with the distance into the colour of the low sky behind it."""
    import layout as L
    t = m.node_tree
    out = next(n for n in t.nodes if n.type == "OUTPUT_MATERIAL")
    s = out.inputs[0].links[0].from_socket
    new, link = t.nodes.new, t.links.new
    cd, lp, geo, xyz, at, ma, ex, fa, uv, im, em, mx = (new(k) for k in ("ShaderNodeCameraData", "ShaderNodeLightPath", "ShaderNodeNewGeometry", "ShaderNodeSeparateXYZ", "ShaderNodeMath", "ShaderNodeMath", "ShaderNodeMath", "ShaderNodeMath",
                                                                       "ShaderNodeCombineXYZ", "ShaderNodeTexImage", "ShaderNodeEmission", "ShaderNodeMixShader"))
    ex.operation, ex.inputs[0].default_value = "POWER", math.exp(-1 / SIGHT)
    link(cd.outputs["View Distance"], ex.inputs[1])
    fa.operation, fa.inputs[0].default_value = "SUBTRACT", 1.0
    link(ex.outputs[0], fa.inputs[1])
    cam = new("ShaderNodeMath")
    cam.operation = "MULTIPLY"
    link(fa.outputs[0], cam.inputs[0])
    link(lp.outputs["Is Camera Ray"], cam.inputs[1])
    link(geo.outputs["Incoming"], xyz.inputs[0])             # from the surface to the camera; seen from the camera it is the opposite direction
    at.operation = "ARCTAN2"
    link(xyz.outputs[1], at.inputs[0])
    link(xyz.outputs[0], at.inputs[1])
    ma.operation = "MULTIPLY_ADD"                            # column of the scan: 0.5 - azimuth / 360 deg, turned with the sun
    ma.inputs[1].default_value = -1 / (2 * math.pi)
    ma.inputs[2].default_value = L.SKY_U + math.radians(L.SUN["az"]) / (2 * math.pi) + 0.5
    link(at.outputs[0], ma.inputs[0])
    link(ma.outputs[0], uv.inputs[0])
    uv.inputs[1].default_value = 0.5
    link(uv.outputs[0], im.inputs[0])
    im.image, im.extension = image(AIR, True), "REPEAT"
    link(im.outputs[0], em.inputs[0])
    link(cam.outputs[0], mx.inputs[0])
    link(s, mx.inputs[1])
    link(em.outputs[0], mx.inputs[2])
    link(mx.outputs[0], out.inputs[0])
    m.cycles.emission_sampling = "NONE"


def tex_files(key):
    """key: 'acg/Name_2K' or 'ph/name_2k'; returns {color, normal, rough, disp, opacity, metal, ao}"""
    d = os.path.join(ASSETS, key)
    out = {}
    for f in sorted(glob.glob(d + "/*")):
        b = os.path.basename(f).lower()
        for k, pats in dict(color=("_color", "diffuse"), normal=("normalgl", "nor_gl"), rough=("rough",), disp=("displacement",), opacity=("opacity",),
                            metal=("metalness",), ao=("ambientocclusion", "ao.jpg")).items():
            if any(p in b for p in pats):
                out[k] = f
    return out


FULL = ("concrete_floor_03", "Concrete047A", "PavingStones112", "PavingStones070", "large_grey_tiles", "Granite002B", "large_sandstone_blocks_01", "sandstone_blocks_08", "Asphalt031", "Terrazzo005", "ManholeCover011", "LeafSet")


def half(path):
    """2k scans that no camera comes close to, and all 2k roughness maps, are used at 1k (memory): copy in assets/derived/half."""
    key = os.path.basename(os.path.dirname(path))
    if not key.lower().endswith("_2k") or not path.lower().endswith((".jpg", ".png")):
        return path
    if key.startswith(FULL) and not any(k in os.path.basename(path).lower() for k in ("rough", "metalness")):
        return path
    out = os.path.join(ASSETS, "derived", "half", key + "_" + os.path.splitext(os.path.basename(path))[0] + ".jpg")
    if not os.path.exists(out):
        os.makedirs(os.path.dirname(out), exist_ok=True)
        im = bpy.data.images.load(path)
        im.scale(im.size[0] // 2, im.size[1] // 2)
        im.filepath_raw, im.file_format = out, "JPEG"
        im.save(quality=94)
        bpy.data.images.remove(im)
    return out


def image(path, data=False):
    path = half(path)
    im = bpy.data.images.load(path, check_existing=True)
    im.colorspace_settings.name = "Non-Color" if data else "sRGB"
    return im


WET_BOX = (-6.0, 26.0, -16.0, 18.0)                         # x0, x1, y0, y1 of the map of the drying ground


def wet_map():
    """The map of build_scene.weather(): R how damp the ground still is, G how much rain came there. Until it exists: half dry everywhere."""
    p = os.path.join(ASSETS, "derived", "wet.png")
    if not os.path.exists(p):
        im = bpy.data.images.new("wet0", 16, 16)
        im.pixels.foreach_set(np.tile(np.array([0.4, 1.0, 0.0, 1.0], np.float32), 256))
        im.filepath_raw, im.file_format = p, "PNG"
        im.save()
        bpy.data.images.remove(im)
    return p


class Nodes:
    """Short-hand for node trees: n = Nodes(material); x = n.mix(a, b, f) ..."""

    def __init__(self, m):
        self.t = m.node_tree
        self.t.nodes.clear()
        self.out = self.t.nodes.new("ShaderNodeOutputMaterial")
        self.c = {}

    def new(self, kind, ins=None, **props):
        x = self.t.nodes.new(kind)
        for k, v in props.items():
            setattr(x, k, v)
        for k, v in (ins or {}).items():
            self.put(x.inputs[k], v)
        return x

    def put(self, sock, v):
        if v is None:
            return
        if isinstance(v, bpy.types.NodeSocket):
            self.t.links.new(v, sock)
        elif isinstance(v, bpy.types.Node):
            self.t.links.new(v.outputs[0], sock)
        else:
            sock.default_value = v if not (isinstance(v, (tuple, list)) and len(v) == 3 and sock.type == "RGBA") else (*v, 1.0)

    def uv(self, tile, rot=0.0, off=(0, 0)):
        k = ("uv", tile, rot, off)
        if k not in self.c:
            s = 1.0 / np.broadcast_to(np.asarray(tile, float), (2,))
            u = self.c.setdefault("tc", self.new("ShaderNodeUVMap", uv_map="UVMap"))
            self.c[k] = self.new("ShaderNodeMapping", {"Vector": u, "Scale": (float(s[0]), float(s[1]), 1.0), "Rotation": (0, 0, rot), "Location": (*off, 0)}).outputs[0]
        return self.c[k]

    def pos(self):
        return self.c.setdefault("pos", self.new("ShaderNodeNewGeometry")).outputs["Position"]

    def objpos(self):
        return self.c.setdefault("tco", self.new("ShaderNodeTexCoord")).outputs["Object"]

    def img(self, path, vec, data=False, ext="REPEAT", interp="Linear"):
        x = self.new("ShaderNodeTexImage", {"Vector": vec}, image=image(path, data), extension=ext, interpolation=interp)
        return x.outputs[0]

    def noise(self, scale, vec=None, detail=3.0, rough=0.55):
        return self.new("ShaderNodeTexNoise", {"Vector": vec if vec is not None else self.pos(), "Scale": scale, "Detail": detail, "Roughness": rough}).outputs[0]

    def ramp(self, v, a, b, lo=0.0, hi=1.0):
        return self.new("ShaderNodeMapRange", {"Value": v, "From Min": a, "From Max": b, "To Min": lo, "To Max": hi}).outputs[0]

    def math(self, op, a, b=None, c=None, clamp=False):
        x = self.new("ShaderNodeMath", operation=op, use_clamp=clamp)
        for i, v in enumerate((a, b, c)):
            if v is not None:
                self.put(x.inputs[i], v)
        return x.outputs[0]

    def mix(self, a, b, f, blend="MIX"):
        x = self.new("ShaderNodeMix", data_type="RGBA", blend_type=blend)
        self.put(x.inputs["Factor"], f)
        self.put(x.inputs[6], a if not isinstance(a, tuple) else (*a, 1.0)[:4])
        self.put(x.inputs[7], b if not isinstance(b, tuple) else (*b, 1.0)[:4])
        return x.outputs[2]

    def grey(self, v):
        return self.new("ShaderNodeCombineColor", {0: v, 1: v, 2: v}).outputs[0]

    def mul(self, c, v):
        """colour times a scalar socket"""
        return self.mix(c, self.grey(v), 1.0, "MULTIPLY")

    def hsv(self, c, h=0.5, s=1.0, v=1.0):
        return self.new("ShaderNodeHueSaturation", {"Color": c, "Hue": h, "Saturation": s, "Value": v}).outputs[0]

    def attr(self, name):
        return self.new("ShaderNodeAttribute", attribute_name=name).outputs["Fac"]

    def normal(self, path, vec, strength=1.0):
        return self.new("ShaderNodeNormalMap", {"Strength": strength, "Color": self.img(path, vec, True)}, uv_map="UVMap").outputs[0]

    def bump(self, h, dist, strength=1.0, normal=None):
        x = self.new("ShaderNodeBump", {"Strength": strength, "Distance": dist, "Height": h})
        self.put(x.inputs["Normal"], normal)
        return x.outputs[0]

    def bsdf(self, color, rough=0.5, metal=0.0, normal=None, link=True, **k):
        x = self.new("ShaderNodeBsdfPrincipled", {"Base Color": color, "Roughness": rough, "Metallic": metal})
        self.put(x.inputs["Normal"], normal)
        for a, v in k.items():
            self.put(x.inputs[a.replace("_", " ")], v)
        if link:
            self.t.links.new(x.outputs[0], self.out.inputs[0])
        return x.outputs[0]

    def rain(self, c, r, normal=None, porous=0.8, cavity=0.0, foot=None, run=0.0, spec=0.5, k=1.0, bias=0.0):
        """The rain of two hours ago, the same for every surface of the world: call it last, just before bsdf().
            c, r, nn, sp = n.rain(c, r, nn, porous=0.8, cavity=joint, foot=L.Z2);  n.bsdf(c, r, 0.0, nn, Specular_IOR_Level=sp)
        porous   how much water darkens the stuff: plaster 1, stone, brick, timber 0.8, asphalt 0.5, varnish 0.2, metal, glass, enamel, leaf 0
                 (0: no dark patch, drops on faces that look up instead)
        cavity   0..1, number or socket: joints, cracks, hollows of the texture; they dry last
        foot     height (m, world) of the ground in front of an upright surface: splash zone of 0.4 m, wet as long as the ground there is
        run      0..1, number or socket: where water comes down a wall (under sills, beside pipes, leaking gutters)
        k        0 switches everything off, 1 = this rain
        bias     -0.3..0.3, number or socket: this stone dries faster (-) or slower (+) than its neighbour, for example 0.2 * tint
        Where the ground has dried and where rain never came is in assets/derived/wet.png, cast by build_scene.weather() from the finished scene
        (sun of the last two hours, open sky, awnings and trees). Outside of WET_BOX: dry where the sun shines on, damp elsewhere."""
        import layout as L
        g = self.new("ShaderNodeNewGeometry")
        N = self.new("ShaderNodeSeparateXYZ", {0: g.outputs["Normal"]})
        el, az = math.radians(L.SUN["el"]), math.radians(L.SUN["az"])
        sun = (math.cos(az) * math.cos(el), math.sin(az) * math.cos(el), math.sin(el))
        lit = self.ramp(self.new("ShaderNodeVectorMath", {0: g.outputs["Normal"], 1: sun}, operation="DOT_PRODUCT").outputs["Value"], 0.0, 0.35)
        up = self.ramp(N.outputs[2], 0.30, 0.75)
        # the map is read a hand's breadth in front of the surface: for a wall that is the ground at its foot
        q = self.new("ShaderNodeVectorMath", {0: g.outputs["Normal"], 1: g.outputs["Position"]}, operation="MULTIPLY_ADD")
        q.inputs[1].default_value = (0.14, 0.14, 0.0)
        self.t.links.new(g.outputs["Position"], q.inputs[2])
        p = self.new("ShaderNodeSeparateXYZ", {0: q.outputs[0]})
        x0, x1, y0, y1 = WET_BOX
        uv = self.new("ShaderNodeCombineXYZ", {0: self.ramp(p.outputs[0], x0, x1), 1: self.ramp(p.outputs[1], y0, y1)})
        tx = self.new("ShaderNodeTexImage", {"Vector": uv}, image=image(wet_map(), True), extension="EXTEND")
        s = self.new("ShaderNodeSeparateColor", {0: tx.outputs[0]})
        inside = self.math("MULTIPLY", self.math("COMPARE", p.outputs[0], (x0 + x1) / 2, (x1 - x0) / 2 - 0.1), self.math("COMPARE", p.outputs[1], (y0 + y1) / 2, (y1 - y0) / 2 - 0.1))
        far = self.math("MULTIPLY_ADD", lit, -0.55, 0.60)
        wet = self.math("ADD", self.math("MULTIPLY", s.outputs[0], inside), self.math("MULTIPLY", far, self.math("SUBTRACT", 1.0, inside)))
        came = self.math("MAXIMUM", s.outputs[1], self.math("SUBTRACT", 1.0, inside))
        d = self.math("MULTIPLY", wet, up)
        if foot is not None:                                  # splashes and rising damp
            h = self.math("SUBTRACT", p.outputs[2], foot)
            rag = self.ramp(self.noise(3.1, detail=5, rough=0.62), 0.3, 0.7, -0.14, 0.14)
            side = self.math("MULTIPLY", self.ramp(self.math("ADD", h, rag), 0.42, 0.04), self.math("SUBTRACT", 1.0, up))
            d = self.math("MAXIMUM", d, self.math("MULTIPLY", side, self.math("MULTIPLY_ADD", wet, 0.8, 0.15)))
        d = self.math("MAXIMUM", d, self.math("MULTIPLY", run, self.math("MULTIPLY_ADD", lit, -0.45, 0.80)))
        if cavity != 0.0:                                     # what lies deep holds its water two to three times as long
            d = self.math("MAXIMUM", d, self.math("MULTIPLY", cavity, self.math("MULTIPLY_ADD", wet, 0.65, 0.40)))
        if bias != 0.0:
            d = self.math("ADD", d, self.math("MULTIPLY", bias, self.ramp(d, 0.02, 0.25)))
        d = self.math("MULTIPLY", self.math("MULTIPLY", d, came), k)
        frag = self.ramp(self.noise(1.9, detail=8, rough=0.66), 0.25, 0.75, -0.30, 0.30)      # it dries in patches with an edge
        d = self.math("MULTIPLY", self.ramp(self.math("ADD", d, self.math("MULTIPLY", frag, self.ramp(d, 0.0, 0.15))), 0.30, 0.68), k)
        if porous > 0:
            c = self.mix(c if not isinstance(c, tuple) else (*c, 1.0)[:4], self.hsv(c if not isinstance(c, tuple) else (*c, 1.0)[:4], s=1.0 + 0.25 * porous, v=1.0 - 0.52 * porous), d)
        r = self.math("MULTIPLY", r, self.math("MULTIPLY_ADD", d, -0.42 if porous > 0 else 0.0, 1.0))
        if porous < 0.25:                                     # drops of 1.5 to 5 mm that have not run off
            v = self.new("ShaderNodeTexVoronoi", {"Vector": self.pos(), "Scale": 150.0})
            z = self.new("ShaderNodeSeparateColor", {0: v.outputs["Color"]})
            rad = self.ramp(z.outputs[0], 0.45, 1.0, 0.0, 0.42)
            drop = self.math("MULTIPLY", self.math("SQRT", self.math("MAXIMUM", self.math("SUBTRACT", self.math("MULTIPLY", rad, rad), self.math("MULTIPLY", v.outputs["Distance"], v.outputs["Distance"])), 0.0)), self.math("MULTIPLY", self.math("GREATER_THAN", d, 0.5), up))
            normal = self.bump(drop, 0.0035, 1.0, normal)
            r = self.mix(self.grey(r), (0.03, 0.03, 0.03), self.math("GREATER_THAN", drop, 0.02))
        return c, r, normal, self.math("MULTIPLY_ADD", d, 0.12, spec, clamp=True)

    def dirt(self, c, foot, k=1.0, high=0.35, tone=(0.22, 0.185, 0.14)):
        """Splashed soil and dust at the foot of an upright thing that stands on the ground at height `foot` (m)."""
        h = self.math("SUBTRACT", self.new("ShaderNodeSeparateXYZ", {0: self.pos()}).outputs[2], foot)
        rag = self.ramp(self.noise(5.0, detail=8, rough=0.7), 0.3, 0.7, -0.45 * high, 0.45 * high)
        f = self.math("MULTIPLY", self.ramp(self.math("ADD", h, rag), high, 0.0), 0.75 * k)
        spots = self.math("MULTIPLY", self.ramp(self.noise(85, detail=2), 0.60, 0.66), self.ramp(h, high * 1.8, 0.0, 0.0, 0.5 * k))
        c = c if not isinstance(c, tuple) else (*c, 1.0)[:4]
        return self.mix(self.mix(c, self.mix(c, tone, 1.0, "MULTIPLY"), f), tone, self.math("MULTIPLY", spots, 0.6))

    def surface(self, s):
        self.t.links.new(s if isinstance(s, bpy.types.NodeSocket) else s.outputs[0], self.out.inputs[0])


def pbr(name, key, tile, val=1.0, sat=1.0, hue=0.5, rough=(0.0, 1.0), nstr=1.0, macro=0.10, tintk=0.12, metal=None, dirt=0.0, rot=0.0, spec=0.5, tone=None, extra=None, rain=None):
    """Material from a scanned set. rain: keywords for Nodes.rain(), e.g. dict(porous=0.8, foot=L.Z2), None = indoors. tile: size of the texture in metres. macro: slow brightness variation in world space, tintk: effect
    of the per-part `tint` attribute, dirt: grime towards the part's `tint`-independent world noise, tone: multiply colour."""
    def build(m):
        n = Nodes(m)
        f = tex_files(key)
        vec = n.uv(tile, rot)
        c = n.img(f["color"], vec)
        if tone:
            c = n.mix(c, tone, 1.0, "MULTIPLY")
        v = n.math("MULTIPLY_ADD", n.attr("tint"), tintk, val)
        if macro:
            v = n.math("ADD", v, n.ramp(n.noise(0.9, detail=4), 0.3, 0.7, -macro, macro))
        c = n.hsv(c, hue, sat, v)
        r = n.img(f["rough"], vec, True) if "rough" in f else 0.6
        if "rough" in f and rough != (0.0, 1.0):
            r = n.ramp(r, 0.0, 1.0, *rough)
        if dirt:
            g = n.ramp(n.noise(2.3, detail=6, rough=0.65), 0.45, 0.72, 0.0, dirt)
            c = n.mix(c, (0.05, 0.043, 0.035), g)
        nn = n.normal(f["normal"], vec, nstr) if "normal" in f and nstr else None
        me = (n.img(f["metal"], vec, True) if "metal" in f else 0.0) if metal is None else metal
        k = dict(color=c, rough=r, normal=nn, metal=me)
        if extra:
            extra(n, k, vec)
        sp = spec
        if rain is not None:
            k["color"], k["rough"], k["normal"], sp = n.rain(k["color"], k["rough"], k["normal"], spec=spec, **rain)
        n.bsdf(k["color"], k["rough"], k["metal"], k["normal"], Specular_IOR_Level=sp)
    MATS[name] = build


def plain(name, color, rough=0.5, metal=0.0, noise=0.0, scale=30.0, bump=0.0, bscale=200.0, wear=None, tintk=0.0, rain=None, **k):
    """Simple material; noise: roughness / brightness mottling, wear: colour that shows through in spots, rain: as in pbr()."""
    def build(m):
        n = Nodes(m)
        c, r = color, rough
        if noise:
            q = n.noise(scale, n.objpos(), 5, 0.6)
            r = n.ramp(q, 0.3, 0.7, max(0.02, rough - noise), min(1.0, rough + noise))
            c = n.hsv(c if not isinstance(c, tuple) else (*c, 1.0), v=n.ramp(q, 0.25, 0.75, 1 - noise * 0.6, 1 + noise * 0.4))
        if tintk:
            c = n.hsv(c if not isinstance(c, tuple) else (*c, 1.0), v=n.math("MULTIPLY_ADD", n.attr("tint"), tintk, 1.0))
        if wear:
            w = n.ramp(n.noise(scale * 0.7, n.objpos(), 8, 0.7), 0.60, 0.68)
            c = n.mix(c if not isinstance(c, tuple) else (*c, 1.0), (*wear, 1.0), w)
        nn = n.bump(n.noise(bscale, n.objpos(), 3), bump) if bump else None
        q = dict(k)
        if rain is not None:
            c, r, nn, q["Specular_IOR_Level"] = n.rain(c, r, nn, spec=k.get("Specular_IOR_Level", 0.5), **rain)
        n.bsdf(c, r, metal, nn, **q)
    MATS[name] = build


def glow(name, color, power):
    def build(m):
        n = Nodes(m)
        n.surface(n.new("ShaderNodeEmission", {"Color": (*color, 1.0), "Strength": power}))
    MATS[name] = build


def pane(name, tint=(0.93, 0.96, 0.95), refl=1.0, rough=0.0):
    """Thin window glass: reflection by Fresnel, straight transmission, no refraction (cheap and noise free). Every pane leans its own way by a fraction of
    a degree and is not quite flat, so each mirrors its own piece of the sky; a film of dust and the strokes of the last cleaning."""
    def build(m):
        n = Nodes(m)
        g = n.new("ShaderNodeNewGeometry")
        own = n.new("ShaderNodeTexWhiteNoise", {"Vector": n.new("ShaderNodeCombineXYZ", {0: n.math("MULTIPLY", g.outputs["Random Per Island"], 91.7), 1: 3.0}).outputs[0]}).outputs["Color"]
        lean = n.new("ShaderNodeVectorMath", {0: own, 1: (0.5, 0.5, 0.5)}, operation="SUBTRACT").outputs[0]
        lean = n.new("ShaderNodeVectorMath", {0: lean, 1: (0.030, 0.030, 0.030)}, operation="MULTIPLY").outputs[0]
        N = n.new("ShaderNodeVectorMath", {0: n.new("ShaderNodeVectorMath", {0: g.outputs["Normal"], 1: lean}).outputs[0]}, operation="NORMALIZE").outputs[0]
        N = n.bump(n.noise(0.9, detail=1), 0.0035, 0.35, N)
        fr = n.new("ShaderNodeFresnel", {"IOR": 1.5, "Normal": N})
        f = n.math("MULTIPLY", fr, 1.75 * refl, clamp=True)            # two surfaces
        lp = n.new("ShaderNodeLightPath")
        f = n.math("MULTIPLY", f, n.math("SUBTRACT", 1.0, lp.outputs["Is Shadow Ray"]))
        mix = n.new("ShaderNodeMixShader", {0: f, 1: n.new("ShaderNodeBsdfTransparent", {0: (*tint, 1.0)}), 2: n.new("ShaderNodeBsdfGlossy", {"Color": (1, 1, 1, 1), "Roughness": rough, "Normal": N})})
        s = n.ramp(n.noise(1.0, n.new("ShaderNodeMapping", {"Vector": n.pos(), "Rotation": (0.5, 0.3, 0.0), "Scale": (2.2, 2.2, 16.0)}).outputs[0], 6, 0.7), 0.50, 0.85, 0.0, 0.035)
        d = n.ramp(n.noise(4.0, detail=7, rough=0.72), 0.35, 0.80, 0.004, 0.030)
        film = n.new("ShaderNodeBsdfDiffuse", {0: (0.62, 0.60, 0.55, 1.0)})
        n.surface(n.new("ShaderNodeMixShader", {0: n.math("ADD", s, d), 1: mix, 2: film}))
    MATS[name] = build


# ------------------------------------------------------------------ objects from files
def gltf(name, res="1k"):
    """Objects of a Poly Haven model, unlinked, matrices applied: {object name: object}."""
    old = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(ASSETS, "models", f"{name}_{res}", f"{name}.gltf"), import_shading="NORMALS")
    out = {}
    for o in [o for o in bpy.data.objects if o not in old]:
        if o.type != "MESH":
            continue
        o.data.transform(o.matrix_world)
        out[o.name.split(".")[0]] = o
    for o in [o for o in bpy.data.objects if o not in old]:
        for c in list(o.users_collection):
            c.objects.unlink(o)
        o.parent = None
        o.matrix_world.identity()
        if o.type != "MESH":
            bpy.data.objects.remove(o)
    return out


def arrays(me):
    """vertices, triangles"""
    me.calc_loop_triangles()
    v = np.empty(len(me.vertices) * 3, np.float32)
    me.vertices.foreach_get("co", v)
    t = np.empty(len(me.loop_triangles) * 3, np.int32)
    me.loop_triangles.foreach_get("vertices", t)
    return v.reshape(-1, 3), t.reshape(-1, 3)


def join(objs, name):
    """One mesh from several objects (materials kept)."""
    c = bpy.data.collections.new("tmp_join")
    bpy.context.scene.collection.children.link(c)
    for o in objs:
        c.objects.link(o)
    with bpy.context.temp_override(active_object=objs[0], selected_editable_objects=objs, object=objs[0]):
        if len(objs) > 1:
            bpy.ops.object.join()
    o = objs[0]
    c.objects.unlink(o)
    bpy.data.collections.remove(c)
    o.name = o.data.name = name
    return o


def move(me, R=EYE, c=(0, 0, 0)):
    import mathutils
    M = mathutils.Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M[i][j] = float(np.asarray(R)[i, j])
        M[i][3] = float(c[i])
    me.transform(M)
    me.update()


def text(body, size, font="Poppins-SemiBold.ttf", depth=0.004, bevel=0.0005):
    """Text as a mesh in the x-y plane, centred, facing +z."""
    cu = bpy.data.curves.new("t", "FONT")
    cu.resolution_u, cu.bevel_resolution = (6 if size > 0.1 else 3), 0
    cu.body, cu.size, cu.extrude, cu.bevel_depth, cu.align_x, cu.align_y = body, size, depth / 2, bevel, "CENTER", "CENTER"
    cu.font = bpy.data.fonts.load(os.path.join(FONTS, font), check_existing=True)
    o = bpy.data.objects.new("t", cu)
    bpy.context.scene.collection.objects.link(o)
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(o)
    return me
