"""
Hard tilted drop: one wheel lands on its shoulder. What that does to the side plate, the sheets between the plates and their screws, in the whole frame, nothing held rigidly.
    python3 mk3/cad/calc_drop.py                                # exits non-zero below a factor of 1.15 against yield

Each landing twice: as if the hub had to take everything alone, and with the edge of the wheel lying on the plate's rim, which takes RIM off the hub.

The frame flies free: the wrench at the wheel's hub is balanced by the inertia of everything the frame carries. Six unit wrenches at the hub are solved once (CalculiX), each with the
rigid acceleration it gives; every landing is a sum of them. Plates, pan, deck and bulkheads touch each other only where a screw holds them (discs of 9 mm). Left out: mast box, bays,
drawers, belt panels, arms as struts between the plates (they would only help), and the contact of the flanges beside the screws.
Loads: calc_wheel.py's side, largest values for the hardest tread, landing on |y| 142 of the wheel, the wheel's own inertia already taken off.
"""
import subprocess
import sys
import tempfile

import gmsh

import arm as A
import body as B
import calc_body as C
from base import *

STATES = {"35 kg from 0.29 m, 39 kg from 0.25 m": (11300.0, -5800.0, -678.0)}      # radial (away from the ground), along y (- towards the robot's middle), N m about the axis through the point of contact's radius
PITCH = (-45, -30, -15, 0, 15, 30, 45)                            # deg, body against the ground
RIM = (2300.0, 262.0, 35.0)                                         # N along the axle, mean radius, half of the arc around the point of contact (deg)
NEED = 1.15
E_AL, NU = 70.0e3, .33
R_DISC, SLIT = 4.5, 0.1


def pieces():
    P, J, _ = C.built(("wheel", "arm", "body"))
    scr = [(n, j) for n, j in J.items() if n.startswith(("pan_screw", "deck_screw", "bulkhead_screw"))]
    out = {}
    for s, sg in (("L", 1), ("R", -1)):
        mine = [j.seat for n, j in scr if j.seat[1] * sg > 0]
        fill = [cyl(4.6, (x, sg * 60, z), (x, sg * 65, z)) for x, _, z in mine] + [cyl(1.51, (j.seat[0], sg * 60, j.seat[2]), (j.seat[0], sg * 65, j.seat[2])) for j in J.values() if j.d == 3 and f"plate_{s}" in j.members]
        q = P[f"plate_{s}"].shape
        if sg < 0:                                                  # the far plate only passes the load on: its outline and large windows, 5 mm all over
            f = max((f for f in q.intersect(box(-400, 400, -62.9, -62.8, -400, 400)).Faces() if f.Center().y < -62.89), key=lambda f: f.Area())
            q = cq.Solid.extrudeLinear(f.outerWire(), [w for w in f.innerWires() if cq.Face.makeFromWires(w).Area() > 200], Vector(0, 5, 0)).translate(Vector(0, -65 + 62.9, 0))
        out[f"plate_{s}"] = solid(q.fuse(tube(26.0, 58.0, (0, sg * 45, 0), (0, sg * 60, 0)), *fill).clean())
    bh = B.bulkhead().cut(box(-400, 400, -100, 100, -200, B.ZD[1] + SLIT))
    for n, q in (("belly_pan", B.belly_pan()), ("deck", B.deck()), ("bulkhead_F", bh), ("bulkhead_R", B.c2(bh))):
        slit = [box(-400, 400, *sorted((sg * (B.YP - SLIT), sg * (B.YP + 1))), -200, 200).cut(*[cyl(R_DISC, (j.seat[0], sg * 50, j.seat[2]), (j.seat[0], sg * 70, j.seat[2])) for k, j in scr if n in j.members and j.seat[1] * sg > 0]) for sg in (1, -1)]
        out[n] = solid(q.cut(*slit).clean())
    return out, scr, P


def inertia(P):
    """What each piece of the frame carries: {piece: (kg, centre, tensor about it)}; the wheel that lands is not among it, its hub's wrench stands for it."""
    G_ = {}
    for p in P.values():
        if p.body == "wheelL":
            continue
        q, y = mass_props(p), p.shape.Center().y
        if p.body.startswith(("arm", "tip")) or p.name.startswith(("arm_act_F", "arm_act_R")):
            n = A.FAR[1 if (p.body[-1] if p.body.startswith(("arm", "tip")) else p.name[8]) == "F" else -1]
        elif p.body == "wheelR" or y < -40:
            n = "plate_R"
        else:
            n = "plate_L" if y > 40 else "cross"
        G_.setdefault(n, []).append(q)
    return {n: combine(v) for n, v in G_.items()}


def mesh(shapes, tmp, h=8.0):
    gmsh.initialize(["-nt", "1"], interruptible=False)
    for k, v in (("General.Terminal", 0), ("Mesh.MeshSizeMax", h), ("Mesh.MeshSizeMin", 1.2), ("Mesh.MeshSizeFromCurvature", 10), ("Mesh.SecondOrderLinear", 1)):        # straight edges: thin sheets with small discs, curved elements would fold
        gmsh.option.setNumber(k, v)
    tags = {}
    for n, s in shapes.items():
        cq.exporters.export(cq.Workplane(obj=s), f"{tmp}/{n}.step")
        tags[n] = gmsh.model.occ.importShapes(f"{tmp}/{n}.step")
    all_ = [t for n in shapes for t in tags[n] if t[0] == 3]
    _, mp = gmsh.model.occ.fragment(all_[:1], all_[1:])
    gmsh.model.occ.synchronize()
    gmsh.model.mesh.generate(3)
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


def solve(P, T, L, hold, tmp):
    """L: loads on all nodes, one array per step -> displacements, stresses."""
    with open(f"{tmp}/p.inp", "w") as o:
        o.write("*NODE,NSET=ALL\n" + "".join(f"{i + 1},{q[0]:.6f},{q[1]:.6f},{q[2]:.6f}\n" for i, q in enumerate(P)))
        o.write("*ELEMENT,TYPE=C3D10,ELSET=E\n" + "".join(f"{k + 1}," + ",".join(map(str, t + 1)) + "\n" for k, t in enumerate(T)))
        o.write(f"*MATERIAL,NAME=M\n*ELASTIC\n{E_AL},{NU}\n*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n" + "".join(f"{i + 1},{a}\n" for i, a in hold))
        for f in L:
            o.write("*STEP\n*STATIC\n*CLOAD,OP=NEW\n" + "".join(f"{i + 1},{k + 1},{f[i, k]:.9g}\n" for i, k in zip(*np.nonzero(f))) + "*EL FILE\nS\n*NODE FILE\nU\n*END STEP\n")
    q = subprocess.run(["ccx", "p"], cwd=tmp, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"})
    if q.returncode or "*ERROR" in q.stdout:
        raise RuntimeError(f"ccx {q.returncode}: " + q.stdout[-400:])
    R, block = {"DISP": [], "STRESS": []}, None
    for line in open(f"{tmp}/p.frd"):
        if line.startswith(" -4"):
            block = line.split()[1]
            w = {"DISP": 3, "STRESS": 6}.get(block)
            if w:
                R[block].append(np.zeros((len(P), w)))
        elif line.startswith(" -3"):
            block = None
        elif line.startswith(" -1") and block in R:
            R[block][-1][int(line[3:13]) - 1] = [float(line[13 + 12 * m:25 + 12 * m]) for m in range(w)]
    assert len(R["DISP"]) == len(R["STRESS"]) == len(L)
    return np.array(R["DISP"]), np.array(R["STRESS"])


def inner_forces(P, T, U):
    """Nodal forces of the given elements (10-node tetrahedra, 4 points) for the displacements U: what they hand over at their borders."""
    a, b = .58541020, .13819660
    lam, mu = E_AL * NU / (1 + NU) / (1 - 2 * NU), E_AL / 2 / (1 + NU)
    pairs, out, q, u = ((0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)), np.zeros((len(P), 3)), P[T], U[T]
    g4 = np.array([[-1, -1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1.0]])
    for k in range(4):
        l = np.full(4, b)
        l[k] = a
        dN = np.vstack([(4 * l[:, None] - 1) * g4] + [4 * (l[i] * g4[j] + l[j] * g4[i])[None] for i, j in pairs])
        Jm = np.einsum("eni,nj->eij", q, dN)
        B_ = np.einsum("nj,eji->eni", dN, np.linalg.inv(Jm))
        g = np.einsum("eni,enj->eij", u, B_)
        e = (g + g.transpose(0, 2, 1)) / 2
        s = 2 * mu * e + lam * np.trace(e, axis1=1, axis2=2)[:, None, None] * np.eye(3)
        np.add.at(out, T, np.einsum("eij,enj->eni", s, B_) * (np.abs(np.linalg.det(Jm)) / 24)[:, None, None])
    return out


def mises(s):
    return np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))


def turn(F, M, a):
    """Wrench of a level landing with its point of contact a deg further to the front."""
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    return np.r_[R @ F, R @ M]


def main():
    shapes, scr, parts = pieces()
    G_ = inertia(parts)
    tot = combine(list(G_.values()))
    print("carried by " + ", ".join(f"{n} {q['mass']:.2f} kg" for n, q in sorted(G_.items())) + f"; together {tot['mass']:.2f} kg without the wheel that lands", flush=True)
    names, hub = list(shapes), np.array([0, 60.0, 0])
    with tempfile.TemporaryDirectory(prefix="drop_") as tmp:
        P, T, own = mesh(shapes, tmp)
        print(f"{len(P)} nodes, {len(T)} elements", flush=True)
        el = {n: T[own == k] for k, n in enumerate(names)}
        el["cross"] = T[~np.isin(own, [names.index("plate_L"), names.index("plate_R")])]
        top = np.unique(el["plate_L"])
        top = top[(P[top, 1] < 45.01) & (np.hypot(P[top, 0], P[top, 2]) < 59)]
        mt, ct, It = tot["mass"], np.array(tot["com_mm"]), np.array(tot["I_com_kgm2"]) * 1e6        # kg mm2
        wt = {n: body_weights(P, el[n]) for n in G_}
        L = []
        for w in np.eye(6):
            F, M = w[:3], w[3:] * 1e3                               # 1 N, 1 N m at the hub in the plate's plane
            acc, al = F / mt, np.linalg.solve(It, M + np.cross(hub - ct, F))            # N/kg, N/(kg mm)
            f = np.zeros((len(P), 3))
            f[top] = spread(P[top], np.ones(len(top)), F, M, hub)
            for n, q in G_.items():
                c = np.array(q["com_mm"])
                f += spread(P, wt[n], -q["mass"] * (acc + np.cross(al, c - ct)), -np.array(q["I_com_kgm2"]) @ al * 1e6, c)
            left = np.r_[f.sum(0), np.cross(P - hub, f).sum(0) / 1e3]
            assert np.abs(left).max() < 1e-6, left
            L.append(f)
        f_rim = {}
        q = np.unique(el["plate_L"])
        r_, a_ = np.hypot(P[q, 0], P[q, 2]), np.degrees(np.arctan2(P[q, 2], P[q, 0]))
        for a in PITCH:                                             # 1 N on the rim, most of it at the point of contact
            d = np.abs((a_ + 90 - a + 180) % 360 - 180)
            on = (P[q, 1] > 62.3) & (abs(r_ - RIM[1]) < 9.0) & (d < RIM[2])
            if not on.any():
                continue
            f, w = np.zeros((len(P), 3)), np.cos(np.radians(d[on]) * 90 / RIM[2])
            f[q[on], 1] = -w / w.sum()
            F, M = f.sum(0), np.cross(P - hub, f).sum(0)
            acc, al = F / mt, np.linalg.solve(It, M + np.cross(hub - ct, F))
            for n, g in G_.items():
                c = np.array(g["com_mm"])
                f += spread(P, wt[n], -g["mass"] * (acc + np.cross(al, c - ct)), -np.array(g["I_com_kgm2"]) @ al * 1e6, c)
            f_rim[a] = (len(L), np.r_[F, M / 1e3])
            L.append(f)
        far = np.unique(el["plate_R"])
        a, b, c = (far[np.argmin(np.linalg.norm(P[far] - q, axis=1))] for q in ((-170, -60, -170), (170, -60, -170), (0, -60, 200)))
        hold = [(a, 1), (a, 2), (a, 3), (b, 2), (b, 3), (c, 2)]
        U, Sg = solve(P, T, [100 * f for f in L], hold, tmp)       # times 100: more digits in the result file
        U, Sg = U / 100, Sg / 100
    # screws of the plate that is hit: what its elements hand over in each disc
    pl = el["plate_L"]
    discs = {n: np.array([j.seat[0], 60.0, j.seat[2]]) for n, j in scr if j.seat[1] > 0}
    near = {n: np.unique(pl)[(np.abs(P[np.unique(pl)] - c)[:, 1] < 1e-3) & (np.hypot(*(P[np.unique(pl)] - c)[:, (0, 2)].T) < R_DISC + .01)] for n, c in discs.items()}
    some = pl[np.isin(pl, np.concatenate(list(near.values()))).any(1)]
    H = np.array([inner_forces(P, some, u) for u in U])
    N = {n: H[:, q].sum(1) for n, q in near.items()}                # per load: force of the plate's elements on their own border nodes = force of the sheet on the plate, sign turned below
    al = lambda x, y, z: np.min([np.hypot(x - c[0], z - c[2]) for c in discs.values()], axis=0)
    ok_, bad, p4 = {}, 0, C.preload(4, "8.8")
    x, y, z = P.T
    for n in names:
        q = np.unique(el[n])
        d = al(x[q], y[q], z[q])
        ok_[n] = q[(d > (9.0 if n.startswith("plate") else 6.0)) & ~((np.hypot(x[q], z[q]) < 60) & (abs(y[q]) < 59.9))]
    SY = {n: C.SY["al7075" if n.startswith("plate") else "al5052"] for n in names}
    for (title, (Fr, Fy, Mx)), stop in [(q, k) for q in STATES.items() for k in (False, True)]:
        print(f"\n{title}: {Fr / 1e3:.1f} kN radial, {-Fy / 1e3:.1f} kN inward, {-Mx:.0f} N m on the plate; " + (f"{RIM[0] / 1e3:.1f} kN of it on the rim" if stop else "all of it at the hub"))
        worst, S_, total = {}, {}, []
        for a in PITCH:
            w = np.r_[turn(np.array([0, Fy, Fr]), np.array([Mx, 0, 0]), a), np.zeros(len(L) - 6)]
            if stop:
                if a not in f_rim:
                    continue
                k, on = f_rim[a]
                w[k] = RIM[0]
                w[:6] -= RIM[0] * on
            for n in names:
                v = mises(np.tensordot(w, Sg[:, ok_[n]], 1))
                k = int(v.argmax())
                worst[n] = max(worst.get(n, (0,)), (float(v[k]), a, P[ok_[n][k]].round(0).tolist()))
            u = np.tensordot(w, U[:, top], 1)
            A_ = np.zeros((3 * len(top), 6))
            for i, r in enumerate(P[top] - (0, 45.0, 0)):
                A_[3 * i:3 * i + 3, :3], A_[3 * i:3 * i + 3, 3:] = np.eye(3), [[0, r[2], -r[1]], [-r[2], 0, r[0]], [r[1], -r[0], 0]]
            tilt = np.linalg.lstsq(A_, u.reshape(-1), rcond=None)[0][3:]
            rim = np.unique(pl)[np.hypot(*P[np.unique(pl)][:, (0, 2)].T) > 270]
            fit = np.linalg.lstsq(np.c_[np.ones(len(rim)), P[rim][:, (0, 2)]], np.tensordot(w, U[:, rim, 1], 1), rcond=None)[0]
            S_[a] = 1e3 * np.hypot(tilt[0] - fit[2], tilt[2] + fit[1])
            total.append(sum(np.tensordot(w, N[n], 1) for n in discs)[[0, 2]])
            for n in discs:
                f = np.tensordot(w, N[n], 1)
                worst.setdefault("pull", {}).setdefault(n, []).append((-f[1], float(np.hypot(f[0], f[2])), a))
        for n in names:
            v, a, at = worst[n]
            sf = SY[n] / v
            bad += sf < NEED
            print(f"   {n:12s} {v:6.1f} MPa at {at}, body pitched {a:+d} deg    SF {sf:5.2f} (needs {NEED}){'' if sf >= NEED else '   LOW'}")
        print("   lean of the hub against the plate's rim: " + ", ".join(f"{a:+d} deg {v:.1f} mrad" for a, v in S_.items()))
        pu = {n: max(q, key=lambda t: abs(t[0])) for n, q in worst["pull"].items()}
        sh = {n: max(q, key=lambda t: t[1]) for n, q in worst["pull"].items()}
        for n in sorted(pu, key=lambda n: -abs(pu[n][0]))[:6]:
            print(f"   {n:20s} at x {discs[n][0]:5.0f}, z {discs[n][2]:5.0f}: {pu[n][0]:+6.0f} N along its axis ({pu[n][2]:+d} deg), up to {sh[n][1]:5.0f} N across; preload {p4:.0f} N")
        print(f"   all screws together across: {max(np.hypot(*q) for q in total):.0f} N, friction of {len(discs)} preloaded screws {C.MU * p4 * len(discs):.0f} N")
    print("\nFRAME HOLDS" if not bad else "\nBELOW ITS FACTOR")
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
