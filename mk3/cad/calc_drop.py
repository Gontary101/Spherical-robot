"""
The frame as a whole, in free flight: hard tilted drop on one wheel, 50 N on any place of the rim, lifting by the rim, lying on its side, 5 g sideways; the arms' load cases on
their side plates; what the ring between the two drives carries.
    python3 mk3/cad/calc_drop.py            # 10 GB, needs pypardiso; exits non-zero if something is below its factor or touches

Every load is balanced by the inertia of what the frame carries, nothing is held. Both side plates, pan, deck, the housings of the drives with the ring between them and the mast box on it, the arches on the rims.
Plates and sheets hold each other where the screws are (discs of 9 mm), and they press on each other, but do not pull, at the places of pads(). Left out: bays, drawers, belt panels, arms as struts between the plates (they would only help).
Drop: loads of the wheel at the hub from calc_wheel.py and calc_room.py, the wheel's own inertia taken off, the rim's help left out. Its edge touches the rim of the plate: that force is looked at
by itself and together with the hub's.
"""
import hashlib
import re
import sys
import tempfile

import gmsh
import scipy.sparse as sp
from scipy.optimize import nnls
from scipy.sparse.csgraph import connected_components

import arm as A
import body as B
import calc_body as C
import calc_plate as CP
import mesher
import pad_contact
from base import *

STATES = {"drop on |y| 142": (11000.0, -6310.0, -674.0), "drop on |y| 190": (9335.0, -7215.0, -600.0)}      # 35.7 kg from 0.22 m, 39.7 kg from 0.20 m, half a percent above what calc_wheel.py asks; N radial (away from the ground), N along y (- towards the middle), N m at the hub
PITCH = range(-180, 180, 15)                                        # deg, body against the ground
# Design load, not material capacity. The 480 cold patterns peak at 234.90 N.
# Matching the deflection under geometric nonlinearity gives 235.31 N.
# Round up to the next 10 N. Keep all alloy, fatigue and bolt limits unchanged.
# The separate paired_frame diagnostic applies the distributed forces with each hub wrench.
RIM_AT, RIM_F, RIM_R = (-30, -18, 0, 45, 90, 135, 180, 196, 206, 216), 240.0, 267.0
TUMBLE, TUM_F, TUM_M = (-32, -15, 5, 20, 34, 48, 69, 90, 111, 132, 146, 160, 180, 200, 212), 600.0, 25.0 * 130        # tumbled, a fall on both wheels: the ground reaches the printed rim. deg; N towards the axle and N mm about the tangent on 130 mm of its arc (wheel module)
NEED, PUSH, SEAM, OWN, LIFT, OVER, FREE, MADE = 1.15, 50.0, 3.0, 0.6, 1.5, 1.2, 0.3, 0.25              # OWN: mm the wheel itself comes nearer under its share of the weight, with its play
E_AL, NU = 70.0e3, .33
N_LAND, SWINGS, BLOWS = 1000, 10, 40000                                           # life of the wheel in hard landings; full swings of the frame after each, it rings down; blows of LC8 on one arm (calc_arm.py), all taken as hard as the hardest
# Post-formed 6061 pan. Use the specified minimum UTS and 90 MPa for
# the high-cycle screening endpoint (below 97 MPa for the other 6061).
LIFE_AL = {C.PAN_MATERIAL: (260.0, 90.0), "al": (310.0, 97.0), "plate7075": (490.0, 97.0), "al5052": (228.0, 117.0)}           # MPa, tensile and fatigue strength (5e8 turns); line through 0.9 of the first at 1,000 (Shigley), mean stress after Goodman
R_DISC, SLIT = 4.5, 0.1
LAST, FINER = 2.0, 1.2                                              # mm, elements at the deck's outer screws on the plate that carries the arm, as in calc_plate.py; and for the check with a finer mesh
STATION = (-37, -30, -18, -6, 6, 17, 28, 38, 48, 58, 68, 79, 90, 101, 112, 122, 132, 142, 152, 163, 174, 186, 198, 210, 217)
COVER = dict(n=12, pcd=115.2, As=3.39, y=53.0)                      # front cover on the housing: 12 x M2.5 x 12, measured in the maker's STEP file; the maker states neither their grade nor the alloy
NUT = 5.4, 7.9                                                      # mm, hole in the sheet and head of a press nut M4 (PEM CLS-M4)
LENGTH = 0.10                                                       # mm left between axle and frame, at worst: shims in steps of 0.1 (+-0.05), as much again for the two measurements
WARM, HALF = 50.0, B.YP                                           # K, drives at their limit on a long stair while the frame is cold; mm, half the length between the plates
SY_CAST = 140.0                                                    # MPa, housing taken as the weakest usual die-cast aluminium (EN AC-46000: 140)


def drive_housing():
    """Left drive: wall and rear flange of its housing (maker's STEP file: r 55.2 ... 60, flange 6 mm) up to |y| 45, where the hub's seat in pieces() begins."""
    return revolve_y([(43.5, 21.0), (59.0, 21.0), (60.0, 22.0), (60.0, 45.0), (55.2, 45.0), (55.2, 27.0), (43.5, 27.0)])


def pads():
    """Where the flanges of the sheets can press on the plates beside their screws: (sheet, side of y, x, z)."""
    q = [(n, 1, m * x, u) for n, k, zs in (("belly_pan", "pan", (-173.5, -161.0)), ("deck", "deck", (-81.5, -74.5))) for x in (56, 85, 104, 120, B.FLANGE[k] - 1) for m in (1, -1) for u in zs]
    if not B.OFF:                                                   # the sheets' own ends: the edge is broken, so the force is at most a quarter of the thickness beside its middle; the solution picks where
        q += [(n, 1, m * x, B.BEND[k][2] + B.BEND[k][0] * u) for n, k in (("belly_pan", "pan"),) for x in ear(k) for m in (1, -1) for u in (.25, .75)]
    return q + [(n, -sg, -x, z) for n, sg, x, z in q]


def ear(k):
    """|x| of the pads on the end of a sheet beyond its flange."""
    a, b = B.FLANGE[k] + 2 * B.RELIEF[k] + 1.5, B.X_END[k] - 2.5
    return np.linspace(a, b, 2 if b - a < 10 else 3).tolist()


def metal(n):
    if n in ("pan", "belly_pan"):   # joint group and solid respectively
        return C.PAN_MATERIAL
    return "plate7075" if n.startswith(("plate_", "deck")) else "al" if n.startswith("drive") else "al5052"


def ends():
    """Edges of the pan beyond their flanges: they stand B.OFF from the plates and must never touch them."""
    return [(n, sg, m * x, B.BEND[k][2]) for n, k in (("belly_pan", "pan"),) for x in np.linspace(B.FLANGE[k] + 2 * B.RELIEF[k] + 1, B.X_END[k] - .5, 3).tolist() for m in (1, -1) for sg in (1, -1)]


def reliefs():
    """Pan reliefs and the tangent zone of the machined rails."""
    return [(m * (B.FLANGE[n] + B.RELIEF[n]), s * (B.YP - sum(B.BEND[n][:2]) - 1), B.BEND[n][2]) for n in B.BEND for m in (1, -1) for s in (1, -1)] + [
        (m * B.FLANGE["deck"], s * (B.YP - B.RAIL - 2), B.ZD[1]) for m in (1, -1) for s in (1, -1)]


def pieces(real="L"):
    """Use both drilled side plates with their integral arches. The loaded
    side still controls local refinement and the arm loading direction.
    """
    P, J, _ = C.built(CP.MODULES)
    scr = [(n, j) for n, j in J.items() if n.startswith(("pan_screw", "deck_screw"))]
    out = {}
    for s, sg in (("L", 1), ("R", -1)):
        mine = [j.seat for n, j in scr if j.seat[1] * sg > 0]
        fill = [cyl(5.5, (x, sg * 60, z), (x, sg * 65, z)) for x, _, z in mine] + [cyl(1.51, (j.seat[0], sg * 60, j.seat[2]), (j.seat[0], sg * 65, j.seat[2])) for j in J.values() if j.d == 3 and j.members[-1] == f"plate_{s}"]      # tapped holes; those that a screw only passes stay open
        q = P[f"plate_{s}"].shape
        hub = tube(26.0, 58.0, (0, sg * 45, 0), (0, sg * 60, 0))
        out[f"plate_{s}"] = solid(q.fuse(hub, *fill).clean())
    for n, q in (("belly_pan", fuse(B.belly_pan(), *B.end_strips()) if hasattr(B, "end_strips") else B.belly_pan()), ("deck", B.deck())):
        on = {sg: [cyl(R_DISC, (j.seat[0], sg * 50, j.seat[2]), (j.seat[0], sg * 70, j.seat[2])) for _, j in scr if n in j.members and j.seat[1] * sg > 0] for sg in (1, -1)}
        slit = [box(-400, 400, *sorted((sg * (B.YP - SLIT), sg * (B.YP + 1))), -200, 200).cut(*c) for sg, c in on.items() if c]
        out[n] = solid(q.cut(*slit).clean())
    pins = [B.mast_pin(m, n) for m in (1, -1) for n in (1, -1)]
    wall = fuse(*[box(*sorted((m * B.X_LUG, m * B.XB[1])), -5, 5, -60, 60) for m in (1, -1)])
    out["mast_box"] = solid(B.mast_box().fuse(*B.lug_pads(), *[p.intersect(wall) for p in pins]).cut(*[box(*sorted((sg * (B.X_LUG - 1), sg * (B.X_LUG + SLIT))), -27, 27, *sorted((b * 26, b * 43))).cut(
        *[cyl(R_DISC, (sg * 60, a * B.MAST_AT[0], b * B.MAST_AT[1]), (sg * 70, a * B.MAST_AT[0], b * B.MAST_AT[1])) for a in (1, -1)], cyl(B.PIN_R, (sg * 60, 0, b * B.MAST_AT[1]), (sg * 70, 0, b * B.MAST_AT[1]))) for sg in (1, -1) for b in (1, -1)]).clean())      # touches the ring's lugs under its screws only, and at the pins
    out["guide block"] = box(-B.XB[0], -B.XB[0] + 7.8, -B.YW + B.T, B.YW - B.T, B.Z_FOOT, B.GUIDE[1])      # 27 mm of PA12 bend like 7.8 mm of aluminium
    h = drive_housing()                                             # one piece: the preload of the ring's screws keeps its faces closed (axle() checks that)
    out["drive_ring"] = solid(fuse(B.drive_ring(), *[p.cut(wall) for p in pins], B.ring_shim(), h, h.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180)).clean())
    for n, q in out.items():
        assert len(q.Solids()) == 1, f"{n}: {len(q.Solids())} loose pieces"
    return out, scr, P


AXLE = re.compile(r"drive_ring|ring_shim|drive_[LR]|mast_pin_\w+").fullmatch


def inertia(P, full=False):
    """What each piece of the frame carries: {piece: (kg, centre, tensor about it)}; the wheel that lands is not among it, its hub's wrench stands for it. full: with 4 kg of cargo, and
    apart from the rest the drives with their ring, the mast box and what it carries: both bays and the mast."""
    G_ = {"bay_R": [point(B.CARGO["bay"], (-100.0, 0, 90.0))], "cross": [point(B.CARGO["drawer"], (sg * 90.0, 0, -140.0)) for sg in (1, -1)]} if full else {}
    for p in P.values():
        if p.body == "wheelL":
            continue
        q, c = mass_props(p), p.shape.Center()
        if p.body.startswith(("arm", "tip")) or p.name.startswith(("arm_act_F", "arm_act_R")):
            n = A.FAR[1 if (p.body[-1] if p.body.startswith(("arm", "tip")) else p.name[8]) == "F" else -1]
        elif p.body == "wheelR" or c.y < -40:
            n = "plate_R"
        else:
            n = "plate_L" if c.y > 40 else hung(p, c) if full else "cross"
        G_.setdefault(n, []).append(q)
    return {n: combine(v) for n, v in G_.items()}


def hung(p, c):
    if AXLE(p.name):
        return "axle"
    if p.name.startswith(("mast_box", "lug_pad")):
        return "mast_box"
    if B._mast(p.name):
        return "mast"
    return ("bay_F" if c.x > 0 else "bay_R") if 62 < abs(c.x) < 134 and -81 < c.z < 201 and abs(c.y) < 33.5 else "cross"


def point(m, c):
    """Cargo as a cube of 80 mm"""
    return dict(mass=m, com_mm=list(c), I_com_kgm2=(np.eye(3) * m * .08 ** 2 / 6).tolist())


def kept(name, key, make):
    """A long step's result, taken from the folder GYRA_KEEP if it is there: a run that breaks off in the evaluation goes on from here."""
    d = os.environ.get("GYRA_KEEP")
    f = d and os.path.join(d, f"{name}_{hashlib.md5(key).hexdigest()[:16]}.npz")
    if f and os.path.exists(f):
        print(f"{name}: taken from {os.path.basename(f)}", flush=True)
        with np.load(f) as q:
            return [q[k] for k in sorted(q.files)]
    out = make()
    if f:
        os.makedirs(d, exist_ok=True)
        np.savez(f[:-4] + ".part.npz", **{f"a{i}": v for i, v in enumerate(out)})
        os.replace(f[:-4] + ".part.npz", f)
    return out


def mesh(shapes, tmp, h=8.0, fine=()):
    """fine: (point, size of the elements within 16 mm of it)"""
    for n, s in shapes.items():
        cq.exporters.export(cq.Workplane(obj=s), f"{tmp}/{n}.step")

    def model():
        tags = {n: gmsh.model.occ.importShapes(f"{tmp}/{n}.step") for n in shapes}
        all_ = [t for n in shapes for t in tags[n] if t[0] == 3]
        mp = gmsh.model.occ.fragment(all_[:1], all_[1:])[1] if len(all_) > 1 else [all_]
        gmsh.model.occ.synchronize()
        f, b = gmsh.model.mesh.field, []
        for p, v in fine:
            b.append(f.add("Ball"))
            for k, x in (("XCenter", p[0]), ("YCenter", p[1]), ("ZCenter", p[2]), ("Radius", 16.0), ("Thickness", 12.0), ("VIn", v), ("VOut", h)):
                f.setNumber(b[-1], k, x)
        if b:
            b.append(f.add("Min"))
            f.setNumbers(b[-1], "FieldsList", b[:-1])
            f.setAsBackgroundMesh(b[-1])
        return tags, mp
    (tags, mp), _ = mesher.fill(model, h, min([1.2, *(v for _, v in fine)]), log=lambda t: print(t, flush=True))
    gmsh.model.mesh.setOrder(2)
    nt, X, _ = gmsh.model.mesh.getNodes()
    pos = np.full(int(nt.max()) + 1, -1)
    pos[nt.astype(int)] = np.arange(len(nt))
    T, own, i = [], [], 0
    for k, n in enumerate(shapes):
        for _ in [t for t in tags[n] if t[0] == 3]:
            for d, v in mp[i]:
                et, _, en = gmsh.model.mesh.getElements(3, v)
                q = en[list(et).index(11)].reshape(-1, 10).astype(int)[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
                T.append(pos[q])
                own += [k] * len(q)
            i += 1
    gmsh.finalize()
    T = np.vstack(T)
    ids, T = np.unique(T, return_inverse=True)
    return X.reshape(-1, 3)[ids], T.reshape(-1, 10), np.array(own)


def volumes(P, T):
    q = P[T[:, :4]]
    return np.abs(np.einsum("ij,ij->i", np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0]), q[:, 3] - q[:, 0])) / 6


def spread(P, w, F, M, about):
    """Forces on the points P, weight w times a linear function of the place, with the sum F (N) and the moment M (N mm) about `about`."""
    r = P - about
    X = np.array([[0 * w, -r[:, 2], r[:, 1]], [r[:, 2], 0 * w, -r[:, 0]], [-r[:, 1], r[:, 0], 0 * w]])      # cross(r, f) = X f; f = a + cross(b, r) = a - X b
    K = np.block([[np.eye(3) * w.sum(), -(X * w).sum(2)], [(X * w).sum(2), -np.einsum("ikn,kjn,n->ij", X, X, w)]])
    s = np.linalg.solve(K, np.r_[F, M])
    return w[:, None] * (s[:3] + np.cross(s[3:], r))


def body_weights(P, T):
    """Share of every node in a constant body force on the elements T (10 nodes: a twentieth less than nothing on the corners, a fifth on the edges)."""
    w, v = np.zeros(len(P)), volumes(P, T)
    np.add.at(w, T[:, :4], -v[:, None] / 20)
    np.add.at(w, T[:, 4:], v[:, None] / 5)
    return w


def strain(X, T, L):
    """Strain matrix of the elements T (gmsh's order of nodes) at the barycentric point L, and det J."""
    a, b, c, d = 4 * np.asarray(L)
    g = np.array([[a - 1, 0, 0, 0], [0, b - 1, 0, 0], [0, 0, c - 1, 0], [0, 0, 0, d - 1], [b, a, 0, 0], [0, c, b, 0], [c, 0, a, 0], [d, 0, 0, a], [0, 0, d, c], [0, d, 0, b]])
    d = (g[:, 1:] - g[:, :1]).T
    J = np.einsum("ab,ebc->eac", d, X[T])
    G = np.einsum("eab,bc->eac", np.linalg.inv(J), d)
    H = np.zeros((len(J), 6, 30))
    for k, (i, j) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0))):
        H[:, k, j::3] = G[:, i]
        if i != j:
            H[:, k, i::3] = G[:, j]
    return H, abs(np.linalg.det(J))


GAUSS = np.full((4, 4), .1381966011) + np.eye(4) * (.5854101966 - .1381966011)
ELAST = np.zeros((6, 6))
ELAST[:3, :3] = E_AL / (1 + NU) / (1 - 2 * NU) * (NU * np.ones((3, 3)) + (1 - 2 * NU) * np.eye(3))
ELAST[3:, 3:] = np.eye(3) * E_AL / 2 / (1 + NU)


class Frame:
    """Displacements for any number of loads with one factorization."""

    def __init__(self, h=14.0 if "--coarse" in sys.argv else 8.0, real="L", fine=(), last=LAST):          # --coarse: a third of the memory, to compare two drawings, not to judge
        shapes, self.scr, parts = pieces(real)
        self.real, self.sg = real, 1 if real == "L" else -1
        fine = [*fine, *((p, FINER) for p in reliefs()), *(((m * 270.2, self.sg * 64.5, -93.9), 3.0) for m in (1, -1)), *((j.seat, last) for n, j in self.scr if abs(j.seat[0]) > (105 if n.startswith("deck") else 120) and (j.seat[1] * self.sg > 0 or n.startswith("pan")))]
        self.G = inertia(parts, True)
        self.wheel = {s: combine([mass_props(p) for p in parts.values() if p.body == "wheel" + s]) for s in "LR"}
        with tempfile.TemporaryDirectory(prefix="frame_") as tmp:
            what = [(n, round(s.Volume(), 3), np.round(s.Center().toTuple(), 4).tolist(), len(s.Faces())) for n, s in shapes.items()], h, [(np.round(tuple(p), 4).tolist(), v) for p, v in fine]
            X, T, own = kept("mesh", repr(what).encode(), lambda: mesh(shapes, tmp, h, fine))
        T, self.names = T[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]], list(shapes)
        self.X, self.el = X, {n: T[own == k] for k, n in enumerate(self.names)}
        g = connected_components(sp.csr_matrix((np.ones(len(T) * 9), (np.repeat(T[:, 0], 9), T[:, 1:].ravel())), shape=(len(X),) * 2), False)[1]
        loose = {n: X[np.unique(t[g[t[:, 0]] != np.bincount(g).argmax()])].mean(0).round(1).tolist() for n, t in self.el.items() if (g[t[:, 0]] != np.bincount(g).argmax()).any()}
        assert not loose and len(np.unique(T)) == len(X), f"not joined to the rest: {loose}, nodes without an element: {len(X) - len(np.unique(T))}"
        self.r, self.a = np.hypot(X[:, 0], X[:, 2]), np.degrees(np.arctan2(X[:, 2], X[:, 0]))
        far = np.unique(self.el["plate_R"])
        a, b, c = (far[np.argmin(np.linalg.norm(X[far] - q, axis=1))] for q in ((-170, -60, -170), (170, -60, -170), (0, -60, 200)))
        self.free = np.setdiff1d(np.arange(3 * len(X)), [3 * a, 3 * a + 1, 3 * a + 2, 3 * b + 1, 3 * b + 2, 3 * c + 1])        # six supports that see no force: the loads are balanced
        self.R, self.key, self.pads = [], {}, []
        cross = np.vstack([self.el["belly_pan"], self.el["deck"]])
        wt = {"cross": body_weights(X, cross), "axle": body_weights(X, self.el["drive_ring"]), "mast_box": body_weights(X, self.el["mast_box"])} | {n: body_weights(X, self.el[n]) for n in ("plate_L", "plate_R")}
        q = np.unique(self.el["mast_box"])
        near = lambda sg, at, r: q[(abs(X[q, 0] - sg * B.XB[1]) < 1e-3) & (np.min([np.hypot(X[q, 1] - y, X[q, 2] - z) for y, z in at], axis=0) < r)]
        for n, i in (("bay_F", near(1, B.BAY_AT, 7.0)), ("bay_R", near(-1, B.BAY_AT, 7.0)), ("mast", np.unique(self.el["guide block"]))):      # the bays pull at their screws
            assert len(i) > 11, n
            wt[n] = np.isin(np.arange(len(X)), i) * 1.0
        for n in ("plate_L", "plate_R"):                            # what a plate carries is fixed inside the rim; the rim carries itself
            o, m = wt[n] * RHO["al7075"], (self.r > 235) | (np.abs(X[:, 1]) > B.YO)
            wt[n] = np.where(m, o, o * (self.G[n]["mass"] - o[m].sum()) / o[~m].sum())
        self.wt, self.tot, self.cross = wt, combine(list(self.G.values())), np.unique(cross)
        self.seat = {s: (lambda n: n[(abs(X[n, 1]) < 59.9) & (self.r[n] < 58.1)])(np.unique(self.el["plate_" + s])) for s in "LR"}

    def contact_face(self, n, y):
        c = self.__dict__.setdefault("contact_faces", {})
        if (n, y) not in c:
            c[n, y] = pad_contact.surface(self.X, self.el[n], y)
        return c[n, y]

    def pad(self, k, sheet, sg, x, z):
        """One unit of compression. Its virtual work is the mean opening of the common patch."""
        left = self.contact_face("plate_" + "LR"[sg < 0], sg * 60.)
        right = self.contact_face(sheet, sg * (60. - SLIT))
        loads, area, centre = pad_contact.footprint(self.X, left, right, (x, z))
        self.__dict__.setdefault("footprints", {})[k] = (area, centre)
        q = np.zeros(len(self.X))
        for sign, (nodes, f) in zip((sg, -sg), loads):
            np.add.at(q, nodes, sign * f)
        i = np.flatnonzero(q)
        self.pads.append((i, q[i]))
        force = np.zeros((len(i), 3))
        force[:, 1] = q[i]
        self.add(f"pad {k}", i, force)

    def press(self, w):
        """Adds to the combination w the forces with which sheets and plates press on each other: nonnegative resultants and nonnegative mean gaps to solver tolerance."""
        i = [self.key[f"pad {k}"] for k in range(len(self.pads))]
        if not hasattr(self, "L"):
            self.part = np.stack([q @ self.U[n, 1] for n, q in self.pads])                       # how far each pad opens, per load
            G = self.part[:, i]
            self.L = np.linalg.cholesky((G + G.T) / 2 + np.eye(len(i)) * 1e-9)
        w = w.copy()
        w[i] = nnls(self.L.T, -np.linalg.solve(self.L, self.part @ w), maxiter=3000)[0]
        return w

    def add(self, key, nodes, f):
        """Load f (N) on the nodes, balanced by inertia."""
        q = np.zeros((len(self.X), 3))
        q[nodes] = f
        ct, It = np.array(self.tot["com_mm"]), np.array(self.tot["I_com_kgm2"]) * 1e6
        acc, al = q.sum(0) / self.tot["mass"], np.linalg.solve(It, np.cross(self.X - ct, q).sum(0))
        for n, g in self.G.items():
            c = np.array(g["com_mm"])
            q = q + spread(self.X, self.wt[n], -g["mass"] * (acc + np.cross(al, c - ct)), -np.array(g["I_com_kgm2"]) @ al * 1e6, c)
        assert np.abs(np.r_[q.sum(0), np.cross(self.X, q).sum(0) / 1e3]).max() < 1e-6
        self.key[key] = len(self.R)
        self.R.append(q)

    def place(self, a, half, r0, r1, edge=False):
        """Nodes of the left plate's rim on its outer face, or on its outer edge."""
        n = np.unique(self.el["plate_L"])
        n = n[(self.r[n] > r0) & (self.r[n] < r1) & (abs((self.a[n] - a + 180) % 360 - 180) < half) & (self.X[n, 1] < 65.01)]
        return n[self.r[n] > self.r[n].max() - .5] if edge else n[self.X[n, 1] > self.X[n, 1].max() - .7]

    def outer(self, a, half=5.0):
        """Outermost strip of the left plate and its arch at the polar angle a: there the printed rim is held, and hands over what is done to it at r 281."""
        n = np.unique(self.el["plate_L"])
        return n[(self.r[n] > B.R_PLATE - 18) & (abs((self.a[n] - a + 180) % 360 - 180) < half) & (self.X[n, 1] > 59.9)]

    def solve(self):
        key = hashlib.md5(self.X.tobytes())
        for f in self.R:
            key.update(f.tobytes())
        self.U, = kept("solution", key.digest(), lambda: [self.solved()])

    def solved(self):
        from pypardiso import PyPardisoSolver                      # MKL; pip install pypardiso
        X, T, fr = self.X, np.vstack(list(self.el.values())), self.free
        new = np.full(3 * len(X), -1)
        new[fr] = np.arange(len(fr))
        K = sp.csr_matrix((len(fr), len(fr)))
        for q in np.array_split(T, max(1, len(T) // 40000)):
            k = 0
            for L in GAUSS:
                H, J = strain(X, q, L)
                k = k + np.einsum("eki,kl,elj,e->eij", H, ELAST, H, J / 24, optimize=True)
            dof = new[(3 * q[:, :, None] + np.arange(3)).reshape(len(q), 30)]
            i, j = np.repeat(dof, 30, 1).ravel(), np.tile(dof, (1, 30)).ravel()
            m = (i >= 0) & (j >= i)
            K = K + sp.coo_matrix((k.ravel()[m], (i[m], j[m])), shape=K.shape).tocsr()
        U = np.zeros((3 * len(self.X), len(self.R)))
        ps = PyPardisoSolver(mtype=2)
        ps.factorize(K)
        for i in range(0, len(self.R), 32):                         # all loads at once took 41 GB
            U[self.free, i:i + 32] = ps.solve(K, np.asfortranarray(np.stack([f.ravel()[self.free] for f in self.R[i:i + 32]], 1)))
        ps.free_memory(everything=True)
        return U.reshape(len(self.X), 3, -1)

    def motion(self, n, o):
        """Rigid motion (6, about o) of the nodes n, per load."""
        H = np.zeros((3 * len(n), 6))
        for i, w in enumerate(np.eye(3)):
            H[i::3, i], H[:, 3 + i] = 1, np.cross(w, self.X[n] - o).ravel()
        return np.linalg.lstsq(H, self.U[n].reshape(len(H), -1), rcond=None)[0]

    def stress(self, T, W):
        """Largest von Mises stress of each element of T under each column of W (combinations of the loads)."""
        out = np.zeros((len(T), W.shape[1]))
        for k in np.array_split(np.arange(len(T)), max(1, len(T) * max(W.shape[1], 300) // 9000000)):
            u = (self.U[T[k]] @ W).reshape(len(k), 30, -1)
            for L in GAUSS:
                s = np.einsum("ij,ejk,ekw->eiw", ELAST, strain(self.X, T[k], L)[0], u, optimize=True)
                out[k] = np.maximum(out[k], np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1)))
        return out

    def stress_peak(self, T, W, *, cuda=False, block=4096, combinations=768):
        """Largest equivalent stress and first winning case per element.

        Work on all four quadrature points, all combinations and all elements
        in bounded memory. Associate the linear strain and stress operators
        with the displacement responses *before* applying the load cases.
        Omit only identically zero rows of W. No modal or load truncation.
        """
        if (W.ndim != 2 or not W.shape[1] or W.shape[0] != self.U.shape[2]
                or not np.isfinite(W).all() or min(block,combinations) <= 0):
            raise ValueError("invalid load matrix or block size")
        peak = np.zeros(len(T))
        winner = np.zeros(len(T),dtype=np.int64)
        active = np.flatnonzero(np.any(W != 0.,axis=1))
        if not len(active):
            return peak,winner
        if cuda:
            import cupy as xp
        else:
            xp = np
        weights = xp.asarray(np.ascontiguousarray(W[active],dtype=np.float64))
        # The squared norm of these five components is exactly von Mises².
        # The hydrostatic component is in the null space.
        projection = np.zeros((5,6))
        projection[0,:2] = np.sqrt(.75),-np.sqrt(.75)
        projection[1,:3] = .5,.5,-1.
        projection[2:,3:] = np.sqrt(3.)*np.eye(3)
        operator = projection @ ELAST
        for first in range(0,len(T),block):
            k = slice(first,first+block)
            t = T[k]
            m = len(t)
            ix = xp.arange(m)
            u = np.take(self.U[t],active,axis=-1).reshape(m,30,-1)
            best = xp.zeros(m,dtype=xp.float64)
            case = xp.zeros(m,dtype=xp.int64)
            for L in GAUSS:
                H = strain(self.X,t,L)[0]
                basis = xp.asarray(((operator @ H) @ u).reshape(m*5,-1))
                for j in range(0,weights.shape[1],combinations):
                    s = (basis @ weights[:,j:j+combinations]).reshape(m,5,-1)
                    q = xp.sum(s*s,axis=1)
                    w = xp.argmax(q,axis=1)
                    value = q[ix,w]
                    better = (value > best) | ((value == best) & (j+w < case))
                    case = xp.where(better,j+w,case)
                    best = xp.maximum(best,value)
            if cuda:
                best,case = xp.asnumpy(best),xp.asnumpy(case)
            peak[k] = np.sqrt(best)
            winner[k] = case
        if not np.isfinite(peak).all():
            raise FloatingPointError("invalid peak stress")
        return peak,winner

    def handed(self, T, nodes, W):
        """Force (N) and moment about the origin (N m) that the elements T take in at the nodes, per column of W."""
        T = T[np.isin(T, nodes).any(1)]
        u, f = (self.U[T] @ W).reshape(len(T), 30, -1), 0
        for L in GAUSS:
            H, J = strain(self.X, T, L)
            f = f + np.einsum("eji,jk,ekl,elw,e->eiw", H, ELAST, H, u, J / 24, optimize=True)
        f, m, x = f.reshape(len(T), 10, 3, -1), np.isin(T, nodes), self.X[T]
        q = lambda i, j: np.einsum("en,enw,en->w", x[..., i], f[:, :, j], m)
        return np.einsum("enkw,en->kw", f, m), np.stack([q(1, 2) - q(2, 1), q(2, 0) - q(0, 2), q(0, 1) - q(1, 0)]) / 1e3


def turn(F, M, a):
    """Wrench of a level landing with its point of contact a deg further to the front."""
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    return np.r_[R @ F, R @ M]


# both wheels on the ground: N on the tread (of 6.5 kN the wheel itself needs 1.4: 5.1 at the hub, calc_wheel.py) and |y| of the contact (crown 90, shoulder rib 109), left and right; degrees between axle and ground
LEVEL = {"axle level, on the crowns": ((6500.0, 90.0), (6500.0, 90.0), 0.0), "axle level, on the shoulders": ((6500.0, 109.0), (6500.0, 109.0), 0.0),
         "axle 2 deg off, left low": ((8900.0, 109.0), (2500.0, 90.0), 2.0), "axle 2 deg off, right low": ((2500.0, 90.0), (8900.0, 109.0), -2.0)}


def level(fr, name, a):
    """Both hubs loaded at once, the body pitched by a: the tread's force less what the wheel itself needs. The far wheel is part of plate_R in inertia(): there it is taken out again."""
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    R, t = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]]), math.radians(LEVEL[name][2])
    F = [q * R @ np.array([0, -math.sin(t), math.cos(t)]) for q, _ in LEVEL[name][:2]]
    P = [R @ np.array([0, sg * y, -282.0]) for sg, (_, y) in zip((1, -1), LEVEL[name][:2])]
    tot = combine([*fr.G.values(), fr.wheel["L"]])
    ct = np.array(tot["com_mm"])
    acc = sum(F) / tot["mass"]
    al = np.linalg.solve(np.array(tot["I_com_kgm2"]) * 1e6, sum(np.cross(p - ct, f) for p, f in zip(P, F)))
    w = {}
    for k, f, p in zip("LR", F, P):
        g = fr.wheel[k]
        o = np.array(g["com_mm"])
        q, m = -g["mass"] * (acc + np.cross(al, o - ct)), -np.array(g["I_com_kgm2"]) @ al * 1e6
        w |= {f"hub {k}{i}": v for i, v in enumerate(np.r_[f + q, (np.cross(p - O[k], f) + np.cross(o - O[k], q) + m) / 1e3])}
    at = np.array(fr.G["plate_R"]["com_mm"])
    return w | {f"lump plate_R{i}": v for i, v in enumerate(np.r_[-q, -m - np.cross(o - at, q)])}


HEAD, HEAD_F = np.array([0, 0, 290.0 + S.MAST_TRAVEL]), 490.0      # top of the raised head; N at which the mast's rods begin to stay bent (calc_body.py): they are to be the first to go


O = {"L": np.array([0, 60.0, 0]), "R": np.array([0, -60.0, 0])}


def loads(fr):
    X = fr.X
    for s in "LR":
        for i, w in enumerate(np.eye(6)):                           # 1 N, 1 N m at the hub in the plate's inner face
            fr.add(f"hub {s}{i}", fr.seat[s], spread(X[fr.seat[s]], np.ones(len(fr.seat[s])), w[:3], w[3:] * 1e3, O[s]))
    for a in STATION:                                               # by hand on the printed rim, middle of its outer edge
        n, e, p = fr.outer(a), B.pxz(1.0, a), np.array([B.pxz(281.0, a)[0], 63.0, B.pxz(281.0, a)[1]])
        fr.add(f"push {a}", n, spread(X[n], np.ones(len(n)), np.array([0, 1, 0]), np.zeros(3), p))
        fr.add(f"lift {a}", n, spread(X[n], np.ones(len(n)), np.array([e[0], 0, e[1]]), np.zeros(3), p))
    for a in TUMBLE:
        n, (x, z) = fr.outer(a, 15.0), B.pxz(1.0, a)
        n = n[X[n, 1] < 80.1]
        w, p = np.ones(len(n)), np.array([B.pxz(240.0, a)[0], 63.0, B.pxz(240.0, a)[1]])
        fr.add(f"tumbled {a}", n, spread(X[n], w, np.array([-x, 0, -z]), np.zeros(3), p))
        fr.add(f"twisted {a}", n, spread(X[n], w, np.zeros(3), np.array([-z, 0, x]), p))
    for a in RIM_AT:
        n = fr.outer(a)
        fr.add(f"rim {a}", n, spread(X[n], np.ones(len(n)), np.array([0, -1, 0]), np.zeros(3), np.array([B.pxz(RIM_R, a)[0], 63.0, B.pxz(RIM_R, a)[1]])))
    arm_loads(fr)
    for n, w in zip("xy", np.eye(3)):                               # 1 N on the top of the raised head
        fr.add(f"head {n}", slice(None), spread(X, fr.wt["mast"], w, np.cross(HEAD, w), np.zeros(3)))
    for n, g in fr.G.items():                                       # 1 N, 1 N mm on what each piece carries: for the modes
        for i, w in enumerate(np.eye(6)):
            fr.add(f"lump {n}{i}", slice(None), spread(X, fr.wt[n], w[:3], w[3:], np.array(g["com_mm"])))
    fr.solve()


def arm_seats(fr):
    """Nodes under the ring of the actuator on the real plate and round the trunnion's bearing in the other one; the arm's frame of axes: the front arm is the rear one after half a turn about z."""
    t, X = np.array((fr.sg, fr.sg, 1.0)), fr.X
    a, b = np.unique(fr.el["plate_" + fr.real]), np.unique(fr.el["plate_" + "LR"[fr.sg > 0]])
    r = lambda n: np.hypot(X[n, 0] - t[0] * CP.C0[0], X[n, 2])
    return t, a[(r(a) > 43) & (r(a) < 59) & (abs(X[a, 1]) < 60.01)], b[r(b) < r(b).min() + .3]


def arm_loads(fr):
    t, a, b = arm_seats(fr)
    for i, w in enumerate(np.eye(6)):                               # 1 N, 1 N m on the ring of the actuator that sits on the real plate
        fr.add(f"arm {i}", a, spread(fr.X[a], np.ones(len(a)), t * w[:3], t * w[3:] * 1e3, t * CP.C0))
    for n, w in zip("xz", np.eye(3)[[0, 2]]):
        fr.add(f"trunnion {n}", b, spread(fr.X[b], np.ones(len(b)), t * w, np.zeros(3), t * TRUNNION))
    for k, p in enumerate(pads()):
        fr.pad(k, *p)


TRUNNION = CP.C0 * (1, 0, 1) + (0, CP.YT, 0)


def arm_mask(c, t):
    r = np.hypot(c[:, 0] - t[0] * CP.C0[0], c[:, 2])
    # Seat exclusions stop at the outer plate face. The metal above the
    # seat, including the root radii, must be checked under the arm loads.
    under = (r < 60) & (abs(c[:, 1] - t[1] * 60) < 6)
    trunnion = (r < 19) & (c[:, 1] * t[1] < -59)
    return (abs(c[:, 1]) > B.YO) | ~(under | trunnion)


def arms(R):
    """The arm whose actuator sits on the real plate: LC5 ... LC7b as if it had no trunnion in the other plate; LC8, a blow of 5 ms, with it: with its largest play and
    without any, and with the actuator's bearing from rigid to softer than the bench test allows. calc_plate.py holds the same plate rigidly at its screws, which makes the stress beside them too high; here pan and deck give."""
    fr, keep, c, who = R.fr, R.judged, R.c, "rear arm, plate_L" if R.fr.sg > 0 else "front arm, plate_R"
    t, a, b = arm_seats(fr)
    R.judged = keep & arm_mask(c, t)
    tt, k = np.r_[t, t][:, None], [fr.key[f"arm {i}"] for i in range(6)]
    m = tt * (fr.motion(a, t * CP.C0) - fr.motion(b, t * CP.C0))
    q = tt * (fr.motion(b, t * TRUNNION) - fr.motion(a, t * TRUNNION))
    pl = type("Ring", (), dict(C=m[:, k], inv={}, soft=(q[0, fr.key["trunnion x"]] + q[2, fr.key["trunnion z"]]) / 2))
    print(f"\n{who}: its ring turns {pl.C[3, 3] * 1e3:.3f} mrad per N m about x, {pl.C[5, 5] * 1e3:.3f} about z (plate held at its screws: calc_plate.py); trunnion against ring {pl.soft * 1e3:.3f} mm per kN")
    n6 = lambda v: {f"arm {i}": x for i, x in enumerate(v)}
    for n, (_, _, need) in CP.CASES.items():
        S_ = list(CP.states(n, np.arange(-90, 155.1, 15.0 if n == "LC8" else 10.0), (-1.0, 0.0, 1.0), "R" if fr.sg > 0 else "F"))
        alone = [(CP.say(g), n6(CP.on_ring(F, at))) for F, at, g, _ in S_]
        if n == "LC8":
            R.judge(f"{who}, LC8 as if without a trunnion: for information", alone, 0.0)
            alone = []
            for what, k, play in (("bearing rigid", 1e10, 0.0), ("bearing at the bench test's limit", CP.K_TILT, CP.PLAY), ("bearing softer than that", CP.K_LOW, CP.PLAY)):
                for gap in (0.0, CP.GAP):
                    for F, at, g, _ in S_:
                        v, *_, f = CP.two_supports(pl, F, at, k, play, gap)
                        alone.append((f"{CP.say(g)}, {what}{', trunnion with its play' if gap else ''}", n6(v) | {"trunnion x": -f[0], "trunnion z": -f[2]}))
            print(f"\nLC8: the trunnion pushes up to {max(math.hypot(w['trunnion x'], w['trunnion z']) for _, w in alone):.0f} N on its plate; a rigid bearing in the actuator puts up to "
                  f"{max(CP.closes(pl, F, at) for F, at, _, _ in S_):.0f} N m on the ring alone before the trunnion's play of {CP.GAP * 1e3:.0f} um is used up", end="")
        W = R.judge(f"{who}, {n}: " + ("with its trunnion" if n == "LC8" else "as if without a trunnion") + ", robot free", alone, need, BLOWS if n == "LC8" else N_LAND)
        u = m @ W
        print(f"   the actuator's ring moves by up to {np.linalg.norm(u[:3], axis=0).max():.2f} mm and turns by {np.linalg.norm(u[3:], axis=0).max() * 1e3:.1f} mrad against the other plate")
    R.judged = keep


def finer(R, real):
    """The arm's cases once more with smaller elements where they are worst: the share by which the stress changes."""
    at = {tuple(p): FINER for (t, n), (sf, need, p) in R.top.items() if need and sf < 2 * need}
    fr = Frame(real=real, fine=list(at.items()), last=LAST / 1.6)
    arm_loads(fr)
    fr.solve()
    Q, bad = Report(fr), 0
    print(f"\n{len(fr.X)} nodes: once more with elements of {FINER} mm at {len(at)} places")
    arms(Q)
    print("\nfiner mesh against the first one: stress")
    for k, (sf, need, p) in R.top.items():
        if need and sf < 2 * need:
            d = sf / Q.top[k][0] - 1
            bad += d > .05
            print(f"   {k[0].split(':')[0]:28s}{k[1]:14s}{d:+7.1%}   SF {sf:.2f} -> {Q.top[k][0]:.2f}{'   TOO COARSE' if d > .05 else ''}")
    return bad + Q.bad


def finer_frame(R):
    """Every case of the frame once more with smaller elements at the reliefs of pan and deck and wherever a factor is below twice its mark."""
    at = {tuple(p): FINER / 1.6 for (t, n), (sf, need, p) in R.top.items() if need and sf < 2 * need}
    fr = Frame(fine=[*at.items(), *((p, FINER / 1.6) for p in reliefs())])
    loads(fr)
    Q, bad = Report(fr), 0
    print(f"\n{len(fr.X)} nodes: once more with elements of {FINER / 1.6:.2f} mm at the reliefs and at {len(at)} places")
    for t, (cases, need, blows) in R.done.items():
        Q.judge(t, cases, need, blows)
    print("\nfiner mesh against the first one: stress")
    for k, (sf, need, p) in R.top.items():
        if need and sf < 2 * need:
            d = sf / Q.top[k][0] - 1
            bad += d > .05
            print(f"   {k[0].split(':')[0]:60s}{k[1]:14s}{d:+7.1%}   SF {sf:.2f} -> {Q.top[k][0]:.2f}{'   TOO COARSE' if d > .05 else ''}")
    return bad + Q.bad


def modes(fr, up=0.0):
    """Frequencies (Hz) and shapes of the free frame with its masses as lumps: plate_L with pack L, plate_R with pack R and its wheel, axle, mast box, bays, mast (raised by up, its rods rigid), drawers. A lump moves with the frame as spread() loads it."""
    k = [(n, i) for n in fr.G for i in range(6)]
    at = {n: np.array(g["com_mm"]) + (np.array([0, 0, up]) if n == "mast" else 0) for n, g in fr.G.items()}
    lift = np.eye(len(k))                                           # force at the raised centre = the same force at the old one and a moment
    j = 6 * list(fr.G).index("mast")
    lift[j + 4, j], lift[j + 3, j + 1] = up, -up
    c, u = [fr.key[f"lump {n}{i}"] for n, i in k], []
    A = [spread(fr.X, fr.wt[n], w[:3], w[3:], np.array(fr.G[n]["com_mm"])) for n in fr.G for w in np.eye(6)]
    F = lift.T @ np.stack([np.einsum("nd,ndk->k", a, fr.U[:, :, c]) for a in A]) @ lift                                           # motion of lump j under 1 on lump k, each balanced
    G = np.zeros((len(k), len(k)))
    for j, (n, g) in enumerate(fr.G.items()):
        G[6 * j:6 * j + 6, 6 * j:6 * j + 6] = np.diag([g["mass"]] * 3 + [0] * 3) / 1e3 + np.pad(np.array(g["I_com_kgm2"]) * 1e3, (3, 0))      # N per mm/s2, N mm per rad/s2
        u.append(np.vstack([np.hstack([np.eye(3), np.array([[0, z, -y], [-z, 0, x], [y, -x, 0]])]) for x, y, z in [at[n]]] + [np.hstack([np.zeros((3, 3)), np.eye(3)])]))
    R = np.vstack(u)
    P = np.eye(len(k)) - R @ np.linalg.solve(R.T @ G @ R, R.T @ G)
    e, v = np.linalg.eig(P @ F @ P.T @ G)
    o = np.argsort(-e.real)[:4]
    return [(1 / math.sqrt(e[i].real) / 2 / math.pi, k[int(np.argmax(abs(np.sqrt(np.diag(G)) * v[:, i].real)))]) for i in o]


def bolt_vm(preload, pull, shear, factor, area=8.78):
    """MPa on an M4 stress area. Keep preload fixed, factor external actions,
    take all positive opening load on the screw and give friction no credit.
    This screens shank yield, not the countersunk head or installation torque.
    """
    return np.hypot(preload + factor * np.maximum(pull, 0.), math.sqrt(3) * factor * shear) / area


class Report:
    def __init__(self, fr):
        X, self.fr, self.bad, self.top = fr.X, fr, 0, {}            # top: {(title, piece): (factor, needed, place)}
        self.H = {s: fr.motion(fr.seat[s], O[s]) for s in "LR"}
        self.held = {}
        self.done = {}                                              # title: what was judged, to repeat it on a finer mesh
        self.ref = fr.motion(fr.cross[X[fr.cross, 1] > 45], O["L"])
        self.sway = fr.motion(np.unique(fr.el["mast_box"]), np.zeros(3)) - fr.motion(fr.cross, np.zeros(3))
        self.T, self.own = np.vstack(list(fr.el.values())), np.repeat(np.arange(len(fr.names)), [len(t) for t in fr.el.values()])
        self.c = c = X[self.T[:, :4]].mean(1)
        d = np.min([np.hypot(c[:, 0] - j.seat[0], c[:, 2] - j.seat[2]) + 99 * (abs(c[:, 1] - j.seat[1]) > 12) for _, j in fr.scr], axis=0)
        for a, r in ((B.MAST_AT[0], 0.0), (0.0, R_DISC - B.PIN_R)):
            d = np.minimum(d, np.hypot(abs(c[:, 1]) - a, abs(c[:, 2]) - B.MAST_AT[1]) + r + 99 * (abs(abs(c[:, 0]) - B.X_LUG) > 5))
        r, y, pl = np.hypot(c[:, 0], c[:, 2]), abs(c[:, 1]), np.isin(self.own, [k for k, n in enumerate(fr.names) if n.startswith("plate")])
        # not judged: discs under the screws' heads, the hub's seat (drive and snout flange clamp the plate there)
        self.judged = np.where(pl, (d > 9.0) & ~((r < 60) & (y < 65)), d > 6.0) & (self.own != fr.names.index("guide block"))
        self.SY = {n: C.SY[metal(n)] for n in fr.names} | {"drive_ring": C.SY["al"], "drive housing": SY_CAST}
        self.own[(self.own == fr.names.index("drive_ring")) & (y > B.RING_Y)] = len(fr.names)

    def comb(self, d):
        return self.fr.press(np.array([d.get(k, 0.0) for k in self.fr.key]))

    def hub(self, s, w):
        return {f"hub {s}{i}": v for i, v in enumerate(w)}

    def judge(self, title, cases, need, blows=N_LAND):
        W = np.stack([self.comb(w) for _, w in cases], 1)
        self.done[title] = cases, need, blows
        v,which = self.fr.stress_peak(self.T,W,cuda=os.environ.get("GYRA_DROP_CUDA") == "1")
        print(f"\n{title}")
        if B.OFF:
            self.clear(W, cases)
        for n in ("belly_pan", "deck"):                             # what the end of the sheet alone is tried with
            big = {}
            for k, (m, _, x, z) in enumerate(pads()):
                if m == n and abs(x) > 104:
                    _, (x, z) = self.fr.footprints[k]
                    p, u = W[self.fr.key[f"pad {k}"]].max(), (round(abs(x), 1), z)
                    big[u] = max(big.get(u, 0), p)
            print(f"   the plate leans on the {n} at |x|, z with at most " + ", ".join(f"{p:.0f} N at {a:.0f}, {b:.0f}" for (a, b), p in big.items()))
        for k, n in enumerate([*self.fr.names, "drive housing"]):
            q = np.flatnonzero((self.own == k) & self.judged)
            if not len(q):
                continue
            e = v[q].argmax()
            w = which[q[e]]
            sf = self.SY[n] / max(v[q[e]], 1e-9)
            self.bad += sf < need
            life, self.top[title, n] = "", (sf, need, self.c[q[e]].round(1).tolist())
            if 0 < need < LIFT and n != "drive housing":                          # a hard landing: every point from nothing to its largest stress, SWINGS times each
                t = metal(n)
                su, se = LIFE_AL[t]
                lf = .9 * su * (1e3 / blows / SWINGS) ** (math.log10(.9 * su / se) / 5.7) / (v[q[e]] / 2 / (1 - v[q[e]] / 2 / su))
                self.bad += lf < 1
                life = f"; {blows:,} such {'landings' if blows == N_LAND else 'blows'} {lf:.2f}{'' if lf >= 1 else '   LOW'}"
            print(f"   {n:14s}{v[q[e]]:6.1f} MPa of {self.SY[n]:.0f} at {self.c[q[e]].round(0).astype(int).tolist()}, {cases[w][0]}    SF {min(sf, 999):.2f} (needs {need}){'' if sf >= need else '   LOW'}{life}", flush=True)
            if sf < need:                                           # one bad element or a place that really bears it? its neighbours, and its shape: 1 is a regular tetrahedron
                top, far, x = v[q], [], self.fr.X[self.T[q[e], :4]]
                for o in np.argsort(-top)[:4000]:
                    if len(far) < 6 and all(np.linalg.norm(self.c[q[o]] - self.c[q[u]]) > 6 for u in far):
                        far.append(o)
                edge = np.array([np.linalg.norm(x[g] - x[h]) for g in range(4) for h in range(g)])
                near = np.linalg.norm(self.c[q] - self.c[q[e]], axis=1)
                print(f"      shape of that element {math.sqrt(2) * abs(np.linalg.det(x[1:] - x[0])) / (edge ** 2).mean() ** 1.5:.3f}, mean edge {edge.mean():.1f} mm; next to it within 3 mm: median {np.median(top[near < 3]):.0f}, 90 % below "
                      f"{np.quantile(top[near < 3], .9):.0f} MPa; other places: " + ", ".join(f"{top[o]:.0f} at {self.c[q[o]].round(0).astype(int).tolist()}" for o in far[1:]), flush=True)
        return W

    def clear(self, W, cases):
        """What is left between the plates and the ends of the pan when all have bent."""
        fr, X, low = self.fr, self.fr.X, (9e9,)
        if not hasattr(self, "edge"):
            self.edge = []
            for n, sg, x, z in ends():
                p, e = np.unique(fr.el["plate_" + "LR"[sg < 0]]), np.unique(fr.el[n])
                p = p[abs(X[p, 1] - sg * B.YP) < 1e-3]
                p, y = p[np.argsort(np.hypot(X[p, 0] - x, X[p, 2] - z))[:6]], (X[e, 1] * sg)
                e = e[(abs(X[e, 0]) > B.FLANGE["pan" if n[0] == "b" else n] + .1) & (X[e, 0] * x > 0) & (y > B.YP - B.OFF - .01)]
                e = e[np.argsort(abs(X[e, 0] - x))[:6]]
                assert len(e) == 6 and np.hypot(X[p, 0] - x, X[p, 2] - z).max() < 12, (n, sg, x, z)
                self.edge.append((n, sg, x, p, e))
        for n, sg, x, p, e in self.edge:
            g = B.OFF - MADE + sg * (fr.U[p, 1] @ W).min(0) - sg * (fr.U[e, 1] @ W).max(0) if sg > 0 else B.OFF - MADE - (fr.U[p, 1] @ W).max(0) + (fr.U[e, 1] @ W).min(0)
            low = min(low, (float(g.min()), n, sg, x, cases[int(g.argmin())][0]))
        g, n, sg, x, c = low
        self.bad += g < FREE
        self.least = min(getattr(self, "least", low), low)
        print(f"   smallest gap between a plate and the end of a sheet, {B.OFF:g} mm as drawn, {MADE} mm of it for making: {g:.2f} mm at {n}, x {x:.0f}, side {'LR'[sg < 0]}, {c} (needs {FREE}){'' if g >= FREE else '   LOW'}", flush=True)

    def tower(self, W, what):
        """How far mast box and bays, which stand on the axle, move against pan and deck: at the corners of the bays and at the LiDAR's head."""
        m, out = self.sway @ W, []
        for name, q in (("bays", [(x, y, z) for x in B.BAY for x in (x, -x) for y in (-B.YW, B.YW) for z in (B.Z_BAY, 200.0)]), ("LiDAR, mast down", [(0, 0, 320.0)])):
            d = np.stack([m[:3] + np.cross(m[3:], np.array(p), axisa=0).T for p in q])
            out.append(name + " " + ", ".join(f"{v:.2f} mm along {a}" for v, a in zip(abs(d).max((0, 2)), "xyz")))
        print(f"   {what}, against pan and deck: " + "; ".join(out))

    def feet(self, W, cases, need):
        """Screws and pins that hold the mast box on the ring's lugs: a pin gives half of the pull that it has in this model to each of its neighbours."""
        fr, X, p4, t = self.fr, self.fr.X, C.preload(4, "8.8"), self.fr.el["mast_box"]
        q, pull, slip, pin = np.unique(t), [], [], []
        for sg in (1, -1):
            for b in (1, -1):
                F = [fr.handed(t, q[(abs(X[q, 0] - sg * B.X_LUG) < 1e-3) & (np.hypot(X[q, 1] - a * B.MAST_AT[0], X[q, 2] - b * B.MAST_AT[1]) < (R_DISC if a else B.PIN_R) + .01)], W)[0] for a in (1, -1, 0)]
                f = [-sg * f[0] for f in F]
                pull += [np.clip(f[k] + np.clip(f[2], 0, None) / 2, 0, None) for k in (0, 1)]
                slip += [np.hypot(*F[k][1:]) for k in (0, 1)]
                pin.append(np.hypot(*F[2][1:]) + sum(np.clip(np.hypot(*F[k][1:]) - C.MU * (p4 - pull[k - 2]), 0, None) for k in (0, 1)))
        for what, v, allow, name in (("M4 8.8 of the mast box, pull", pull, p4, f"the preload of {p4:.0f} N"), ("pins 8 mm of the mast box, with what the friction of the screws leaves", pin, 1.39 * C.SY["al5052"] * 2 * B.PIN_R * (B.XB[1] - B.X_LUG), "yield of the hole's wall")):
            v = np.array(v)
            i = np.unravel_index(v.argmax(), v.shape)
            self.line(f"{what}: {v[i]:.0f} N, {cases[i[1]][0]}, against {name}", allow / max(v[i], 1e-9), need, f"; across a screw at most {np.max(slip):.0f} N" if what[0] == "M" else "")

    def line(self, text, sf, need, more=""):
        self.bad += sf < need
        print(f"   {text}    SF {sf:.2f} (needs {need}){'' if sf >= need else '   LOW'}{more}")

    def screws(self, W, cases, need):
        """Pull and shear in the screws between plates and sheets, and what they do to the sheets: since the ends stand off, flanges and screws carry all of it. Friction is not counted as a help."""
        fr, X, p4, out = self.fr, self.fr.X, C.preload(4, "8.8"), []
        for n, j in fr.scr:
            if n.startswith("deck") and (j.grade != "10.9" or j.T * 1000 / (.2 * j.d) != p4):
                raise ValueError("update screw allowables and preload")
            pl = fr.el["plate_L" if j.seat[1] > 0 else "plate_R"]
            q = np.unique(pl)
            q = q[(abs(abs(X[q, 1]) - 60) < 1e-3) & (np.hypot(X[q, 0] - j.seat[0], X[q, 2] - j.seat[2]) < R_DISC + .01)]
            F = fr.handed(pl, q, W)[0]
            out.append((n, F[1] * np.sign(j.seat[1]), np.hypot(F[0], F[2])))        # forces of the plate's elements: pulled inward by the sheet = the plate takes in an outward force
        for what, k, allow, name in (("pull", 1, p4, f"the preload of {p4:.0f} N"), ("across", 2, 370 * 8.78, "yield of the shank in shear, 3249 N")):
            n = max(out, key=lambda t: t[k].max())
            self.line(f"M4 joints at the lower 8.8 rating, {what}: {n[k].max():.0f} N in {n[0]}, {cases[int(n[k].argmax())][0]}, against {name}", allow / max(n[k].max(), 1e-9), need)
        deck = [q for q in out if q[0].startswith("deck")]
        # Align the force components by screw and case, including after slip.
        vm = np.array([bolt_vm(p4, t, v, need) for _, t, v in deck])
        i, j = np.unravel_index(vm.argmax(), vm.shape)
        self.line(f"deck M4 10.9 combined, {deck[i][0]}, {cases[j][0]}, external loads x{need:g}, "
                  f"nominal preload {p4:.0f} N: {vm[i, j]:.1f} MPa of 900",
                  900. / max(vm[i, j], 1e-9), 1.)
        # Through thread, discount two pitches for the entrance and screw end.
        # Half circumference shear-area screen. Add full external pull to preload.
        le, d, sy = B.RAIL - 2 * .7, 3.3, C.SY[metal("deck")]
        for what, k, allow, pre in (("thread shear", 1, .5 * math.pi * d * le * sy / math.sqrt(3), p4),
                                    ("bearing", 2, d * le * sy, 0.)):
            n = max(deck, key=lambda q: q[k].max())
            demand = pre + max(n[k].max(), 0.)
            self.line(f"deck M4 {what} screen, {n[0]}: {demand:.0f} N including {pre:.0f} N preload against {allow:.0f} N",
                      allow / max(demand, 1e-9), need)
        for sheet, t in (("pan", B.TP),):
            own, y = [q for q in out if q[0].startswith(sheet)], C.SY[metal(sheet)]
            for what, k, allow, name in (("across on the wall of the press nut's hole", 2, NUT[0] * t * y, f"{NUT[0]} x {t:g} mm at the yield of the sheet"),
                                         ("pull of the press nut through the sheet", 1, min(math.pi / 4 * (NUT[1] ** 2 - NUT[0] ** 2), math.pi * NUT[1] * t / 3 ** .5) * y, "yield under its head and round it")):
                n = max(own, key=lambda q: q[k].max())
                self.line(f"{sheet}, {what}: {n[k].max():.0f} N in {n[0]}, {cases[int(n[k].argmax())][0]}, against {allow:.0f} N, {name}", allow / max(n[k].max(), 1e-9), need)
        slip = np.array([t[2] - C.MU * np.clip(p4 - np.clip(t[1], 0, None), 0, None) for t in out]).max(1)
        print(f"      friction is passed in {int((slip > 0).sum())} of {len(out)} screws for some milliseconds: check them after such a drop")

    def axle(self, W, cases, need):
        """Moment, shear and thrust along the axle through both drives, and its screws."""
        fr, t, out, p4 = self.fr, self.fr.el["drive_ring"], {}, B.RING_T * 1e3 / (.2 * 4)
        q = np.unique(t)
        for s, y in (("L", 45.0), ("R", -45.0)):
            out[s] = fr.handed(t, q[(abs(fr.X[q, 1] - y) < 1e-3) & (fr.r[q] < 58.1)], W)

        def at(s, y):                                               # about (0, y, 0)
            F, M = out[s]
            return np.hypot(M[0] - y / 1e3 * F[2], M[2] + y / 1e3 * F[0]), np.hypot(F[0], F[2]), F[1] * (-1 if s == "L" else 1)
        for what, s, y, n, pcd, allow, name in (("front cover of the drive, 12 x M2.5", "L", COVER["y"], COVER["n"], COVER["pcd"], 640 * COVER["As"], "yield of 8.8, 2170 N"), ("ring on the left drive, 10 x M4", "L", B.RING_Y, 10, 106.0, p4, f"the preload of {p4:.0f} N"),
                                                ("ring on the right drive, 10 x M4", "R", -B.RING_Y, 10, 106.0, p4, f"the preload of {p4:.0f} N")):
            M, V, N = at(s, y)
            f = 4e3 * M / n / pcd - N / n                           # the thrust inward closes the joint
            k = int(f.argmax())
            self.line(f"{what}: {M[k]:.0f} N m, {V[k] / 1e3:.1f} kN across, {N[k] / 1e3:.1f} kN pressing: {f[k]:.0f} N in the worst screw, {cases[k][0]}, against {name}", allow / max(f[k], 1e-9), need,
                      f"; friction {C.MU * p4 * n / V.max():.2f} times the shear" if n == 10 else "")
        for s, y in (("L", B.RING_Y), ("R", -B.RING_Y)):            # what is left of the seat's motion when its rigid part is taken off
            n = q[(abs(fr.X[q, 1] - y) < 1e-3) & (fr.r[q] < 58.1)]
            rr, o = fr.X[n] / fr.r[n][:, None] * (1, 0, 1), np.array([0, y, 0])
            m, u = fr.motion(n, o) @ W, np.einsum("njk,kw->njw", fr.U[n], W)
            d = u - m[:3] - np.stack([np.cross(m[3:, w], fr.X[n] - o) for w in range(W.shape[1])], 2)
            e, z = np.einsum("nj,njw->nw", rr, d), d[:, 1]
            print(f"      seat of drive {s} on the ring: out of round by {np.ptp(e, axis=0).max() * 1e3:.0f} um, out of flat by {np.ptp(z, axis=0).max() * 1e3:.0f} um")
        f = max(4e3 * at(s, y)[0].max() / 1060 for s, y in (("L", B.RING_Y), ("R", -B.RING_Y)))
        tau = (p4 + .25 * f) / (math.pi * 4 * .75 * 5.5)
        self.line(f"thread M4, 5.5 mm in the drive's rear flange: {tau:.0f} MPa of {.6 * SY_CAST:.0f} in shear (cast alloy of {SY_CAST:.0f} MPa assumed)", .6 * SY_CAST / tau, need)
        l = (self.H["L"] - self.ref) @ W
        l = 1e3 * np.hypot(l[3], l[5])
        print(f"   the hub leans {l.min():.1f} ... {l.max():.1f} mrad against the frame")

    def gap(self, w, a):
        """mm that the rim comes nearer to the wheel on the left hub at a."""
        fr, p, m = self.fr, np.array([B.pxz(282.0, a)[0], 63.0, B.pxz(282.0, a)[1]]), self.H["L"] @ w      # the rim's own bend comes on top
        q = self.held.setdefault(a, fr.motion(fr.outer(a), p)) @ w
        return float(q[1] - m[1] - np.cross(m[3:], p - O["L"])[1])


def fit(R):
    """Ring, drives, plates and sheets make a closed loop: what a wrong length and warm drives do. The drives stand on the plates with their housings, so the loop does not pass their output bearings."""
    fr, k = R.fr, 1e3                                               # 1 kN that presses the hubs apart
    w = R.comb({"hub L1": k, "hub R1": -k})[:, None]
    q = np.unique(fr.el["drive_ring"])
    ring = abs(fr.handed(fr.el["drive_ring"], q[(abs(fr.X[q, 1] - 45.0) < 1e-3) & (fr.r[q] < 58.1)], w)[0][1, 0])
    way = float((R.H["L"] @ w)[1, 0] - (R.H["R"] @ w)[1, 0])
    kf, kr = (k - ring) / way, ring / way                           # N/mm: plates with sheets; ring with the housings
    print(f"\nclosed loop: plates and sheets give {k / kf:.3f} mm per kN at the hubs, ring with both housings {k / kr:.4f}")
    v = R.fr.stress(R.T, w)[:, 0] * (k / (k - ring))                # per kN that the plates take
    top = {n: v[(R.own == fr.names.index(n)) & R.judged].max() for n in ("plate_L", "plate_R", "deck", "belly_pan")}
    warm = 23.6e-6 * WARM * 2 * HALF
    for what, d in (("axle too long after shimming", LENGTH), (f"drives and ring {WARM:.0f} K warmer than the frame", warm), ("both", LENGTH + warm)):
        F = d * kf * kr / (kf + kr)
        n, m = max(top.items(), key=lambda t: t[1] / R.SY[t[0]])
        R.line(f"{what}: {d:.2f} mm, {F:.0f} N between the plates, {F / 10:.0f} N more or less in each screw of the ring; {m * F / 1e3:.0f} MPa in {n}", R.SY[n] / max(m * F / 1e3, 1e-9), LIFT)


def whole():
    fr = Frame()
    print("carried by " + ", ".join(f"{n} {q['mass']:.2f} kg" for n, q in sorted(fr.G.items())) + f"; together {fr.tot['mass']:.2f} kg without the wheel that lands")
    print(f"{len(fr.X)} nodes, elements: " + ", ".join(f"{n} {len(t)}" for n, t in fr.el.items()), flush=True)
    loads(fr)
    R, G, M = Report(fr), C.G, C.M_R
    land = lambda q, a: R.hub("L", turn(np.array([0, q[1], q[0]]), np.array([q[2], 0, 0]), a))
    for name in LEVEL:
        cases = [(f"body pitched {a:+d} deg", level(fr, name, a)) for a in PITCH]
        W = R.judge(f"level fall, both wheels at once, {name}: {LEVEL[name][0][0] / 1e3:.1f} and {LEVEL[name][1][0] / 1e3:.1f} kN on the treads", cases, NEED)
        R.screws(W, cases, NEED)
        R.axle(W, cases, NEED)
        R.feet(W, cases, NEED)
        R.tower(W, "mast and bays move at most")
    for title, q in STATES.items():
        cases = [(f"body pitched {a:+d} deg", land(q, a)) for a in PITCH]
        W = R.judge(f"{title}: {q[0] / 1e3:.1f} kN radial, {-q[1] / 1e3:.1f} kN inward, {-q[2]:.0f} N m, all of it at the hub", cases, NEED)
        R.screws(W, cases, NEED)
        R.axle(W, cases, NEED)
        R.feet(W, cases, NEED)
        R.tower(W, "mast and bays move at most")
    cases = [(f"rim at {a} deg", {f"rim {a}": RIM_F}) for a in RIM_AT] + [(f"rim at {a} deg, with the drop", {f"rim {a}": RIM_F} | land(q, a + 90)) for a in RIM_AT for q in STATES.values()]
    R.judge(f"the wheel's edge bends the printed rim: {RIM_F:.0f} N at r {RIM_R:.0f}", cases, NEED)
    cases = [(f"ground at {a} deg{t}", {f"tumbled {a}": TUM_F, f"twisted {a}": m * TUM_M} | level(fr, "axle level, on the crowns", a + 90)) for a in TUMBLE for m, t in ((1, ""), (-1, ", twisted the other way"))]
    R.judge(f"tumbled, fall on both wheels: {TUM_F:.0f} N of the ground on the printed rim", cases, NEED)
    # the robot on its wheels: both take half of the push and the tipping moment
    res = []
    for a in STATION:
        (x, z), w = B.pxz(281.0, a), {f"push {a}": PUSH}
        for s, sg in (("L", 1), ("R", -1)):
            f = np.array([sg * PUSH * x / 284, -PUSH / 2, sg * PUSH * (z + 295) / 284])
            w |= R.hub(s, np.r_[f, np.cross(np.array([0, sg * 142.0, -295.0]) - O[s], f) / 1e3])
        res.append((R.gap(R.comb(w), a), a))
    print(f"\n{PUSH:.0f} N sideways on the rim, wheels on the ground: mm towards the wheel, by the angle on the rim\n   " + "  ".join(f"{a}:{g:.2f}" for g, a in res))
    g, a = max(res)
    print(f"   at most {g:.2f} mm, at {a} deg; seam {SEAM} mm, the wheel itself comes {OWN} mm nearer: {SEAM - OWN - g:.2f} mm stay free; it would touch at {PUSH * (SEAM - OWN) / g:.0f} N{'' if g < SEAM - OWN else '   TOUCHES'}")
    R.bad += g >= SEAM - OWN
    R.judge(f"hung on one place at the end of the side plate, {M:.0f} kg (each sling takes 60 % at most)", [(f"held at {a} deg", {f"lift {a}": M * G}) for a in STATION if 40 < a < 140], LIFT)
    side = [("5 g sideways", {"hub L1": 2.5 * M * G, "hub R1": 2.5 * M * G}), ("5 g to the other side", {"hub L1": -2.5 * M * G, "hub R1": -2.5 * M * G}), ("lying on its side", {"hub L1": -M * G}), ("falls on its side", {"hub L1": -B.I.LOADS["LC6 fall on the side"]["F"]})]
    R.judge("sideways", side, LIFT)
    W = R.judge("5 g on both wheels", [(t, {f"hub {s}{i}": 2.5 * M * G * m for s in "LR"}) for t, i, m in (("upwards", 2, 1), ("downwards", 2, -1), ("forwards", 0, 1), ("backwards", 0, -1))], LIFT)
    R.tower(W, "mast and bays move at most")
    R.tower(np.stack([R.comb(w) for _, w in side[:2]], 1), "5 g sideways: at most")
    for n, w in side:
        g = max(R.gap(R.comb(w), a) for a in STATION)
        print(f"   {n}: rim {g:.2f} mm towards the wheel{'' if g < SEAM - OWN else '   TOUCHES'}")
        R.bad += g >= SEAM - OWN
    W = R.judge(f"{HEAD_F:.0f} N on the raised head, {HEAD[2]:.0f} mm above the axle", [(f"towards {'+-'[s < 0]}{a}", {f"head {a}": s * HEAD_F}) for a in "xy" for s in (1, -1)], OVER)
    R.feet(W, [(f"towards {t}",) for t in ("+x", "-x", "+y", "-y")], OVER)
    for t, up in (("down", 0.0), ("up", S.MAST_TRAVEL)):
        print(f"first modes, robot free, mast {t}: " + ", ".join(f"{f:.0f} Hz ({n} {'xyz'[i % 3] if i < 3 else 'round ' + 'xyz'[i - 3]})" for f, (n, i) in modes(fr, up)))
    fit(R)
    return R


def one_arm(real):
    fr = Frame(real=real)
    print(f"\n{len(fr.X)} nodes, {real} is the real plate", flush=True)
    arm_loads(fr)
    fr.solve()
    return Report(fr)


def main():
    """--arms: only the arms on their plates; --finer: these with a finer mesh as well; --only=frame, rear or front: one of the three jobs of 40 to 70 minutes."""
    bad, job = 0, next((a[7:] for a in sys.argv if a.startswith("--only=")), "")
    only = "--arms" in sys.argv or "--finer" in sys.argv or job in ("rear", "front")
    for real in {"rear": "L", "frame": "L", "front": "R"}.get(job, "LR"):                 # rear arm on the left plate, front arm on the right one; one after the other, for the memory
        R = None
        R = one_arm(real) if only or real == "R" else whole()
        if job != "frame":
            arms(R)
        bad += R.bad
        if "--finer" in sys.argv:
            R.fr.U = None
            bad += finer(R, real) if only or real == "R" else finer_frame(R) + (finer(R, real) if job != "frame" else 0)
    print((f"\n{'ARMS' if only else 'FRAME'} HOLD{'' if only else 'S'}" + (f", only: {job}" if job else "")) if not bad else f"\n{bad} BELOW ITS FACTOR")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
