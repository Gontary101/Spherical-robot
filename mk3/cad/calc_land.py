"""
Landing of an arm's tip on a stair, calculated again from states saved in the stairs' simulation, with the parts' real give: LC8 of calc_arm.py.
    python3 mk3/cad/calc_land.py                         every landings/*.npz -> land.json (seconds each)
    python3 mk3/cad/calc_land.py --check                 the same with the simulation's own contact and step: must give the recorded forces
    python3 mk3/cad/calc_land.py --tread flat .48 3.2 1.4    force against depth of the tip wheel's polyurethane (finite elements): kind, Poisson's ratio, depth, element size
The simulation (sim/model.py) takes the tip's contact as a spring and damper with 6 ms, steps of 2 ms and a rigid arm: impulse and speed are right, the peak is not.
Here: law of the tread from the finite elements, steps of 0.05 ms, tube, bearings and trunnion as springs in the middle of the arm.
Files landings/<seed>_<F|R>_<10 x force>.npz: state (qpos, qvel) 30 ms before the peak, torques of the drives (tau), model (xml and what was changed in it), recorded wrench at the
root, `info` (3: N along the arm at 100 Hz). Axes of the results: x along the arm to the tip, y outward, z across it.
"""
import glob
import json
import math
import os
import re
import sys

import mujoco
import numpy as np

sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), *p) for p in ((".",), ("..",), ("..", "sim"))]
import model as M

U = np.array([.9018, 0, .43216])                                    # arm in its body frame at stow, front: x mirrored
KB, KS, KT, KX = 8915.0, 4480.0, 2576.0, 20e6                       # tube between its plugs, 0.298 m, as hinges at S0: N m/rad about y, across, twist (tip moves as with 3EI/l3); N/m along, with the bearings
S0 = .2013
GAP = 1.7e-3                                                        # an omni-wheel on the gap between two rollers stands that much lower (36.1 for 37.8: crown and corners of arm.ROLLER); the two wheels are turned 30 deg against each other
E_PU = 35.0                                                         # MPa, polyurethane 86A: 14 (Gent) to 24 (Qi) from the hardness, times 1.5 for a blow of 5 ms; upper end, a stiffer tread lands harder
TAB = {k: (np.array(a) * 1e-3, np.array(b)) for k, a, b in (                                     # --tread, nu .45: depth in mm, N per MPa of Young's modulus; .48 is 5 % stiffer
    ("edge", (0, .25, .5, .875, 1.375, 1.875, 2.375, 2.875, 3.375, 3.875, 4.375, 4.875), (0, .692, 2.053, 4.94, 10.30, 17.28, 25.89, 36.23, 48.50, 62.82, 79.50, 98.92)),
    ("flat", (0, .2, .4, .7, 1.1, 1.5, 1.9, 2.3, 2.7, 3.1, 3.5, 4.0), (0, .821, 2.461, 6.12, 13.08, 22.43, 34.32, 48.98, 66.53, 87.31, 111.8, 148.2)))}


def flexible(x):
    for a in "FR":
        u = U * (-1 if a == "F" else 1, 1, 1); n = np.cross(u, (0, 1, 0)); p = S0 * u
        i = x.index(f'<body name="arm{a}"'); j = x.index(f'<body name="tip{a}"', i)
        head = x[i:j]
        q = re.search(r'<inertial pos="([^"]*)" mass="([^"]*)" (fullinertia="[^"]*")/>', head)
        c, m = np.array(q[1].split(), float), float(q[2]); c2 = c * m / (m - .15) - p
        g = re.search(r'<geom name="arm[^>]*/>', head)[0]
        ft = np.array(re.search(r'fromto="([^"]*)"', g)[1].split(), float); ft[:3] -= p; ft[3:] -= p
        g2 = re.sub(r'fromto="[^"]*"', 'fromto="' + " ".join(f"{v:.6f}" for v in ft) + '"', g)
        f3 = lambda v: " ".join(f"{k:.6f}" for k in v)
        joints = "".join(f'<joint name="{nm}{a}" type="{t}" axis="{f3(ax)}" stiffness="{k}" damping="{d}" armature="0"/>' for nm, t, ax, k, d in
                         (("fx", "slide", u, KX, 2 * .03 * math.sqrt(KX * 1.0)), ("fb", "hinge", (0, 1, 0), KB, 2 * .02 * math.sqrt(KB * .025)), ("fs", "hinge", n, KS, 2 * .02 * math.sqrt(KS * .025)), ("ft", "hinge", u, KT, 2 * .02 * math.sqrt(KT * .0015))))
        new = head.replace(q[0], '<inertial pos="0 0 0" mass="0.15" diaginertia="1e-4 1e-4 1e-4"/>').replace(g, f'<body name="arm{a}f" pos="{f3(p)}"><inertial pos="{f3(c2)}" mass="{m - .15:.4f}" {q[3]}/>{joints}{g2}')
        d, k = 0, i
        for t in re.finditer(r"<body\b|</body>", x[i:]):
            d += 1 if t[0] != "</body>" else -1
            if d == 0:
                k = i + t.start(); break
        tail = x[j:k]
        for t in re.findall(rf'<body name="tip{a}i?" pos="([^"]*)"', tail):
            tail = tail.replace(f'pos="{t}"', f'pos="{f3(np.array(t.split(), float) - p)}"')
        x = x[:i] + new + tail + "</body>" + x[k:]
        ex = "".join(f'<exclude body1="{b.replace("arm" + a, "arm" + a + "f")}" body2="{c_.replace("arm" + a, "arm" + a + "f")}"/>' for b, c_ in re.findall(r'<exclude body1="([^"]*)" body2="([^"]*)"/>', x) if "arm" + a in (b, c_))
        x = x.replace("</contact>", ex + f'<exclude body1="base" body2="arm{a}f"/></contact>')
    return x


def land(f, law="real", k=E_PU, flex=True, dt=5e-5, lam=.3, lock=100.0, gap=(0.0, 0.0)):
    """The landing of file f; law "sim": as in the simulation, flex: arm gives, lam: damping of the tread (s/m), lock: N m s/rad of the one-way clutch when it holds,
    gap: m that the outer and the inner wheel miss, an omni-wheel that stands on the gap between two rollers"""
    z = np.load(f); x0 = str(z["xml"]); m0 = mujoco.MjModel.from_xml_string(x0); x = flexible(x0) if flex else x0
    m = mujoco.MjModel.from_xml_string(x); d = mujoco.MjData(m)
    nm = lambda mm, t, i: mujoco.mj_id2name(mm, t, i)
    B, J = mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_JOINT
    for b in range(1, m0.nbody):
        n, r = nm(m0, B, b), z["body_mass"][b] / m0.body_mass[b]
        for c in [i for i in range(m.nbody) if nm(m, B, i) in (n, n + "f")]:
            m.body_mass[c] *= r; m.body_inertia[c] *= r
        if not n.startswith("arm"):
            m.body_ipos[m.body(n).id] = z["body_ipos"][b]
    m.geom_friction[:] = z["geom_friction"]; m.geom_solref[:] = z["geom_solref"]
    mujoco.mj_setConst(m, d)
    for j in range(m0.njnt):
        n = nm(m0, J, j); i = m.joint(n).id; w, q = {0: (6, 7), 1: (3, 4), 2: (1, 1), 3: (1, 1)}[int(m0.jnt_type[j])]
        d.qpos[m.jnt_qposadr[i]:][:q] = z["qpos"][0][m0.jnt_qposadr[j]:][:q]; d.qvel[m.jnt_dofadr[i]:][:w] = z["qvel"][0][m0.jnt_dofadr[j]:][:w]
    sub = 1 if dt is None else round(.002 / dt); m.opt.timestep = .002 / sub
    a = "F" if "_F_" in os.path.basename(f) else "R"; s = -1 if a == "F" else 1; u = U * (s, 1, 1)
    tip = [m.geom("tip" + a).id, m.geom("tip" + a + "i").id]; every = [m.geom(n).id for n in ("tipF", "tipFi", "tipR", "tipRi")]
    E = np.array([u, (0, -s, 0), np.cross(u, (0, -s, 0))])           # rows: arm's axes in the arm body's frame (front: y outward = +y)
    clutch = m.jnt_dofadr[m.joint("tipF").id]; rf, rm = (m.sensor(n + a).adr[0] for n in ("rf", "rm")); arm = m.body("arm" + a).id
    t = M.Tread(m, d); R, f6 = {k_: [] for k_ in ("t", "qpos", "qvel", "root", "wheel", "at", "sink", "edge")}, np.zeros(6)
    N = len(z["tau"])
    for i in range(N * sub):
        d.ctrl[:] = z["tau"][min(i // sub + 1, len(z["tau"]) - 1)]
        m.dof_damping[clutch] = lock if d.qvel[clutch] < 0 else .0005
        mujoco.mj_checkPos(m, d); mujoco.mj_checkVel(m, d); mujoco.mj_fwdKinematics(m, d); mujoco.mj_makeM(m, d); mujoco.mj_factorM(m, d); mujoco.mj_collision(m, d)
        if d.ncon:
            t.law()
        if law != "sim":
            for c in range(d.ncon):
                d.contact.dist[c] += sum(o for o, w in zip(gap, tip) if w in d.contact.geom[c])
            real(m, d, every, k, lam)
        mujoco.mj_makeConstraint(m, d); mujoco.mj_island(m, d); mujoco.mj_projectConstraint(m, d); mujoco.mj_transmission(m, d); mujoco.mj_sensorPos(m, d)
        mujoco.mj_forwardSkip(m, d, mujoco.mjtStage.mjSTAGE_POS, 0)
        F, P, sk, ed = np.zeros((2, 3)), np.zeros((2, 3)), np.zeros(2), 0
        X = d.xmat[arm].reshape(3, 3)
        for c in range(d.ncon):
            g = d.contact.geom[c]
            for w in (0, 1):
                if tip[w] in g and d.contact.efc_address[c] >= 0:
                    mujoco.mj_contactForce(m, d, c, f6); q = d.contact.frame[c].reshape(3, 3).T @ f6[:3] * (1 if g[1] == tip[w] else -1)
                    if f6[0] > np.linalg.norm(F[w]) * .5: P[w] = E @ X.T @ (d.contact.pos[c] - d.geom_xpos[tip[w]]); ed |= m.geom_type[g[0] if g[1] == tip[w] else g[1]] == mujoco.mjtGeom.mjGEOM_CAPSULE
                    F[w] += q; sk[w] = max(sk[w], -d.contact.dist[c])
        R["t"].append(z["t"][0] + i * .002 / sub); R["root"].append(np.r_[E @ d.sensordata[rf:rf + 3], E @ d.sensordata[rm:rm + 3]]); R["wheel"].append((F @ X) @ E.T); R["at"].append(P); R["sink"].append(sk); R["edge"].append(ed)
        R["qpos"].append(d.qpos.copy()); R["qvel"].append(d.qvel.copy())
        mujoco.mj_implicit(m, d)
    R = {k_: np.array(v) for k_, v in R.items()}; R["z"], R["a"], R["E"] = z, a, E
    return R


def real(m, d, tips, k, lam, D=.02, CT=3000.0):
    """Contacts of the tips: force = k (MPa) * TAB(depth) * (1 + lam * v), v in m/s; of overlapping solids only the deepest counts."""
    seen = []
    for c in np.argsort(d.contact.dist[:d.ncon]) if d.ncon else ():
        g = d.contact.geom[c]; w = g[0] if g[0] in tips else g[1] if g[1] in tips else -1
        if w < 0:
            continue
        o = g[1] if g[0] == w else g[0]; n = d.contact.frame[c][:3]
        if d.contact.dist[c] >= 0 or any(w == a and abs(n @ b) > .94 for a, b in seen):
            d.contact.exclude[c] = 1; continue
        seen.append((w, n.copy())); x = -d.contact.dist[c]; kind = "edge" if m.geom_type[o] == mujoco.mjtGeom.mjGEOM_CAPSULE else "flat"
        q = TAB[kind]; F = k * float(np.interp(x, *q)) if x < q[0][-1] else k * q[1][-1] * (x / q[0][-1]) ** 2.1
        A = m.body_invweight0[m.geom_bodyid[w], 0]; r = (1 - D) / D * A                     # force = - r^-1 (aref)
        d.contact.solimp[c] = D, D, .001, .5, 1; d.contact.solref[c] = -F / x * r * D ** 2 / D, -lam * F * r * D; d.contact.solreffriction[c] = 0, -CT * r * D / m.opt.impratio


def tread(kind, nu, depth, h):
    """Skate wheel 80 x 24, tread radius 12, 13.5 mm of polyurethane on the aluminium core, pressed on a tread or on a nosing of radius 9: quarter model, neo-Hooke, CalculiX"""
    import gmsh, subprocess, tempfile
    d = tempfile.mkdtemp(prefix='tread_'); E, RN, w = 20.0, 9.0, 12.0
    gmsh.initialize(["-nt", "1"], interruptible=False); gmsh.option.setNumber("General.Terminal", 0); o = gmsh.model.occ
    c = 40.0 - w
    q = [(26.5, 0), (26.5, 9), (24, 9), (24.6, 11), (27, 12)] + [(c + w * math.cos(t), w * math.sin(t)) for t in np.radians(np.linspace(90, 0, 2))]      # (r, y), y >= 0
    P = [o.addPoint(0, y, -r) for r, y in q]; m = o.addPoint(0, 0, -c)
    L = [o.addLine(P[i], P[i + 1]) for i in range(5)]; L.append(o.addCircleArc(P[5], m, P[6])); L.append(o.addLine(P[6], P[0]))
    s = o.addPlaneSurface([o.addCurveLoop(L)]); o.revolve([(2, s)], 0, 0, 0, 0, 1, 0, -math.radians(55)); o.synchronize()
    f = gmsh.model.mesh.field; f.add("Box", 1)
    for k, v in dict(VIn=h, VOut=3 * h, XMin=-1, XMax=13, YMin=-1, YMax=11, ZMin=-41, ZMax=-27, Thickness=12).items():
        f.setNumber(1, k, v)
    f.setAsBackgroundMesh(1)
    for k in ("MeshSizeExtendFromBoundary", "MeshSizeFromPoints", "MeshSizeFromCurvature"):
        gmsh.option.setNumber("Mesh." + k, 0)
    gmsh.model.mesh.generate(3); gmsh.option.setNumber("General.Terminal", 0); gmsh.model.mesh.setOrder(2)
    tg, X, _ = gmsh.model.mesh.getNodes(); X = X.reshape(-1, 3); pos = np.zeros(int(tg.max()) + 1, int); pos[tg.astype(int)] = np.arange(len(tg))
    T = []
    for _, t in gmsh.model.getEntities(3):
        a, _, b = gmsh.model.mesh.getElements(3, t)
        T += [n.reshape(-1, 10) for k, n in zip(a, b) if k == 11]
    T = pos[np.vstack(T).astype(int)][:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]; gmsh.finalize()
    used = np.unique(T); new = np.full(len(X), -1); new[used] = np.arange(len(used)); X, T = X[used], new[T]
    v = np.einsum("ij,ij->i", np.cross(X[T[:, 1]] - X[T[:, 0]], X[T[:, 2]] - X[T[:, 0]]), X[T[:, 3]] - X[T[:, 0]]); k = v < 0; T[k] = T[k][:, [0, 2, 1, 3, 6, 5, 4, 7, 9, 8]]
    r, y = np.hypot(X[:, 0], X[:, 2]), X[:, 1]; n = len(X)
    S = {}
    for e, t in enumerate(T, 1):
        for k, i in enumerate(((0, 1, 2), (0, 3, 1), (1, 3, 2), (2, 3, 0)), 1):
            S.setdefault(tuple(sorted(t[list(i)])), []).append((e, k, t[list(i)]))
    torus = np.abs(np.hypot(r - c, y) - w) < .02
    sl = [q[0] for q in S.values() if len(q) == 1 and torus[q[0][2]].all() and X[q[0][2], 0].max() < 26]
    if kind == "flat":
        prof = [(x, -40.002) for x in np.linspace(-.5, 30, 40)]
    else:
        prof = [(RN * math.sin(a), -40.002 - RN + RN * math.cos(a)) for a in np.radians(np.linspace(0, 45, 10))]
        x0, z0 = prof[-1]; prof += [(x0 + u, z0 - u) for u in np.linspace(1.5, 18, 12)]; prof = [(-prof[1][0], prof[1][1])] + prof
    G = [(x, yy, z + dz) for x, z in prof for dz in (0, -2) for yy in np.linspace(-.5, 14, 9)]
    g = lambda i, j, k: n + 1 + 18 * i + 9 * k + j
    inp = "*NODE,NSET=ALL\n" + "".join(f"{i},{a:.6f},{b:.6f},{z:.6f}\n" for i, (a, b, z) in enumerate(np.vstack([X, G]), 1))
    inp += "*ELEMENT,TYPE=C3D10,ELSET=C\n" + "".join(f"{e}," + ",".join(str(i + 1) for i in t) + "\n" for e, t in enumerate(T, 1)) + "*ELEMENT,TYPE=C3D8,ELSET=G\n"
    ne = len(T); top = []
    for i in range(len(prof) - 1):
        for j in range(8):
            ne += 1; top.append(ne)
            inp += f"{ne}," + ",".join(map(str, (g(i, j, 1), g(i + 1, j, 1), g(i + 1, j + 1, 1), g(i, j + 1, 1), g(i, j, 0), g(i + 1, j, 0), g(i + 1, j + 1, 0), g(i, j + 1, 0)))) + "\n"
    held = (np.abs(r - 26.5) < .02) & (y < 9.01) | (np.abs(y - 9) < .02) & (r < 26.6) | (np.abs((y - 9) * .6 - (r - 24) * 2) < .05) & (r < 24.7) | (np.abs((y - 11) * 2.4 - (r - 24.6)) < .05) & (r < 27.05)
    S_ = lambda nm, m_: f"*NSET,NSET={nm}\n" + "".join(f"{i + 1},\n" for i in np.flatnonzero(m_))
    inp += f"*MATERIAL,NAME=PU\n*HYPERELASTIC,NEO HOOKE\n{E / 4 / (1 + nu):.5f},{6 * (1 - 2 * nu) / E:.6f}\n*SOLID SECTION,ELSET=C,MATERIAL=PU\n*MATERIAL,NAME=G\n*ELASTIC\n2e5,.3\n*SOLID SECTION,ELSET=G,MATERIAL=G\n"
    inp += "*SURFACE,NAME=SL\n" + "".join(f"{e},S{k}\n" for e, k, _ in sl) + "*SURFACE,NAME=MA\n" + "".join(f"{e},S2\n" for e in top)
    inp += "*SURFACE INTERACTION,NAME=I\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n*CONTACT PAIR,INTERACTION=I,TYPE=SURFACE TO SURFACE\nSL,MA\n"
    inp += S_("IN", held) + S_("SX", (np.abs(X[:, 0]) < 1e-4) & ~held) + S_("SY", (np.abs(y) < 1e-4) & ~held) + "*NSET,NSET=GN\n" + "".join(f"{n + 1 + i},\n" for i in range(len(G)))
    inp += f"*BOUNDARY\nIN,1,3\nSX,1,1\nSY,2,2\nGN,1,3\n*STEP,NLGEOM,INC=300\n*STATIC\n0.05,1.,1e-5,0.1\n*BOUNDARY\nGN,3,3,{depth}\n*NODE PRINT,NSET=IN,TOTALS=ONLY\nRF\n*NODE PRINT,NSET=GN,TOTALS=ONLY\nRF\n*END STEP\n"
    open(d + "/p.inp", "w").write(inp)
    log = subprocess.run(["ccx", "p"], cwd=d, capture_output=True, text=True).stdout; open(d + "/log", "w").write(log)
    t, name = None, ""
    for l in open(d + "/p.dat"):
        if "total force" in l:
            name, t = l.split("set ")[1].split()[0], float(l.split()[-1])
        elif name and len(l.split()) == 3:
            if name.startswith("IN"):
                F, D = 4 * abs(float(l.split()[2])), t * depth
                print(f"{kind} nu {nu} h {h} depth {D:.3f} mm F/E {F / E:.4f} mm2", flush=True)
            name = ""


def lowpass(v, dt, f=100.0):
    a, y, o = 1 - math.exp(-2 * math.pi * f * dt), np.zeros(v.shape[1]), []
    for q in v:
        y = y + a * (q - y); o.append(y)
    return np.array(o)


def main(check):
    here = os.path.dirname(os.path.abspath(__file__)); out = {}
    for f in sorted(glob.glob(here + "/landings/*.npz")):
        n, z = os.path.basename(f)[:-4], np.load(f); a = 0 if "_F_" in n else 6
        if check:
            R = land(f, "sim", 1.0, False, None, lock=3.0); j = np.abs(R["root"][:, 0]).max(); g = abs(R["E"][0] @ z["root"][:, a:a + 3].T).max()
            print(f"{n:18s} along the arm: recorded {g:.0f} N, again {j:.0f} N", flush=True); continue
        import calc_arm as C
        for word, gap in ((("", (0.0, 0.0)),) if not a else (("", (0.0, 0.0)), (", outer on a gap", (GAP, 0.0)), (", inner on a gap", (0.0, GAP)))):
            R = land(f, gap=gap); W = np.linalg.norm(R["wheel"], axis=2); lo = lowpass(R["root"], 5e-5); keep = {}
            for i in np.flatnonzero(W.sum(1) > 50):                     # instants at which some row of the arm is at its lowest
                for k, (v, al, need) in C.landed(R["wheel"][i], R["at"][i] * 1e3, R["root"][i], R["a"]).items():
                    if v / al > keep.get(k, (0,))[0]:
                        keep[k] = v / al, i
            out[n + word] = dict(speed=round(float((R["sink"][6:] - R["sink"][:-6]).max() / 3e-4), 2), sim100=round(float(z["info"][3])), along=round(np.abs(R["root"][:, 0]).max()), along100=round(np.abs(lo[:, 0]).max()), wheels=W.max(0).round().tolist(),
                          both=round(W.sum(1).max()), bend=round(float(np.abs(R["root"][:, 4]).max()), 1), sideways=round(float(np.abs(R["root"][:, 5]).max()), 1), ms=round(5e-2 * int((W.sum(1) > W.sum(1).max() / 2).sum()), 1), sink=round(float(1e3 * R["sink"].max()), 2),
                          states=[dict(wheel=R["wheel"][i].round(1).tolist(), at=(R["at"][i] * 1e3).round(2).tolist(), root=R["root"][i].round(2).tolist()) for i in sorted({i for _, i in keep.values()})])
            print(n + word, {k: v for k, v in out[n + word].items() if k != "states"}, len(out[n + word]["states"]), "states", flush=True)
    if out:
        json.dump(out, open(here + "/land.json", "w"), indent=0)


if __name__ == "__main__":
    if "--tread" in sys.argv:
        i = sys.argv.index("--tread"); tread(sys.argv[i + 1], *map(float, sys.argv[i + 2:i + 5]))
    else:
        main("--check" in sys.argv)
