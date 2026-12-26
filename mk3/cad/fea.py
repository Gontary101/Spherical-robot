"""
Finite elements on the real CAD parts: gmsh (10-node tetrahedra) + CalculiX, linear static.

    solve(shape, mat, fixed, loads, h) -> dict(smax, s99, umax, mass, nodes)
        fixed: f(x, y, z arrays) -> mask of held nodes (mm); loads: [(mask function, force vector N)] or
        [(mask function, ("torque", point, axis, N mm))], each spread over the picked nodes (area weighting by element faces is
        not needed far from the load, stresses right at loads and supports are excluded through `skip`)
    python mk3/cad/fea.py            # validation: cantilever against beam theory, then every case registered by the modules

A module registers cases with `fea_cases() -> [dict(name, part, mat, fixed, loads, skip, h, sf)]` in calc_<module>.py.
"""
import importlib
import subprocess
import sys
import tempfile

import numpy as np

from base import *

E = {"plate7075": (71.7e3, .33, 430), "al": (69e3, .33, 276), "al7075": (71.7e3, .33, 503), "steel": (205e3, .29, 640), "ss": (193e3, .29, 215), "pc": (2.35e3, .37, 62), "pa12": (1.7e3, .39, 45),
     "petg": (2.0e3, .38, 45), "asa": (2.0e3, .38, 40), "pom": (2.8e3, .37, 65)}            # E MPa, nu, yield MPa (6061-T6, 7075-T6, 8.8, 304...)


def solve(shape, mat, fixed, loads, h=4.0, skip=None, keep=None):
    import gmsh
    tmp = tempfile.mkdtemp(prefix="fea_")
    cq.exporters.export(cq.Workplane(obj=shape), f"{tmp}/p.step")
    gmsh.initialize(["-nt", "1"], interruptible=False)
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(f"{tmp}/p.step")
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", h / 5)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    gmsh.option.setNumber("Mesh.HighOrderOptimize", 1)
    gmsh.model.mesh.generate(3)
    gmsh.model.mesh.setOrder(2)
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    X = xyz.reshape(-1, 3)
    et, _, en = gmsh.model.mesh.getElements(3)
    T = en[list(et).index(11)].reshape(-1, 10).astype(int)
    gmsh.finalize()
    T = T[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]                      # gmsh -> CalculiX node order
    ids = np.unique(T)
    pos = np.full(int(tags.max()) + 1, -1)
    pos[tags.astype(int)] = np.arange(len(tags))
    P = X[pos[ids]]
    e, nu, sy = E[mat]
    hold = ids[fixed(*P.T)]
    F = {}
    for sel, f in loads:
        m = sel(*P.T)
        n, p = ids[m], P[m]
        if not len(n):
            raise RuntimeError("a load selects no nodes")
        if isinstance(f[0], str):
            c, a, M = np.array(f[1], float), np.array(f[2], float), f[3]
            a /= np.linalg.norm(a)
            r = p - c
            r -= np.outer(r @ a, a)
            t = np.cross(a, r)
            fn = t * M / (r * r).sum()
        else:
            fn = np.tile(np.array(f, float) / len(n), (len(n), 1))
        for i, v in zip(n, fn):
            F[i] = F.get(i, 0) + v
    with open(f"{tmp}/p.inp", "w") as o:
        o.write("*NODE,NSET=ALL\n" + "".join(f"{i},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f}\n" for i, p in zip(ids, P)))
        o.write("*ELEMENT,TYPE=C3D10,ELSET=E\n" + "".join(f"{k + 1}," + ",".join(map(str, t)) + "\n" for k, t in enumerate(T)))
        o.write(f"*MATERIAL,NAME=M\n*ELASTIC\n{e},{nu}\n*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n" + "".join(f"{i},1,3\n" for i in hold))
        o.write("*STEP\n*STATIC\n*CLOAD\n" + "".join(f"{i},{k + 1},{v[k]:.6g}\n" for i, v in F.items() for k in range(3) if abs(v[k]) > 1e-12))
        o.write("*NODE PRINT,NSET=ALL\nU\n*EL FILE\nS\n*NODE FILE\nU\n*END STEP\n")
    r = subprocess.run(["ccx", "p"], cwd=tmp, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"})
    if r.returncode or "*ERROR" in r.stdout or not os.path.exists(f"{tmp}/p.frd"):
        raise RuntimeError(f"ccx {r.returncode}{' (killed: out of memory?)' if r.returncode == -9 else ''}: " + r.stdout[-800:])
    U, Sg, block = {}, {}, None
    for line in open(f"{tmp}/p.frd"):
        if line.startswith(" -4"):
            block = line.split()[1]
        elif line.startswith(" -3"):
            block = None
        elif line.startswith(" -1") and block in ("DISP", "STRESS"):
            i = int(line[3:13])
            v = [float(line[13 + 12 * k:25 + 12 * k]) for k in range(3 if block == "DISP" else 6)]
            (U if block == "DISP" else Sg)[i] = v
    s = np.array([Sg[i] for i in ids])
    vm = np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3] ** 2 + s[:, 4] ** 2 + s[:, 5] ** 2))
    u = np.linalg.norm([U[i] for i in ids], axis=1)
    ok = ~skip(*P.T) if skip else np.ones(len(ids), bool)
    k = int(np.argmax(np.where(ok, vm, 0)))
    out = dict(smax=float(vm[ok].max()), at=[round(float(c), 1) for c in P[k]], s99=float(np.percentile(vm[ok], 99.5)), umax=float(u.max()), nodes=len(ids), sy=sy, sf=float(sy / vm[ok].max()))
    if keep:
        np.savez(keep, P=P, T=np.searchsorted(ids, T[:, :4]), vm=vm, U=np.array([U[i] for i in ids]))
    subprocess.run(["rm", "-r", tmp])
    return out


def validate():
    L, b, t, F = 200.0, 20.0, 10.0, 100.0
    r = solve(box(0, L, 0, b, 0, t), "al", lambda x, y, z: x < 1e-6, [(lambda x, y, z: x > L - 1e-6, (0, 0, -F))], h=5.0, skip=lambda x, y, z: x < 20)
    I_ = b * t ** 3 / 12
    d, s = F * L ** 3 / (3 * E["al"][0] * I_), F * (L - 20) * t / 2 / I_
    r2 = solve(tube(8, 12, (0, 0, 0), (0, 0, 120)), "steel", lambda x, y, z: z < 1e-6, [(lambda x, y, z: z > 120 - 1e-6, ("torque", (0, 0, 0), (0, 0, 1), 1e5))], h=3.0, skip=lambda x, y, z: (z < 25) | (z > 95))
    tau = 1e5 * 12 / (math.pi / 2 * (12 ** 4 - 8 ** 4)) * math.sqrt(3)
    print(f"cantilever: deflection {r['umax']:.4f} mm (beam theory {d:.4f}), stress at x = 20 {r['smax']:.1f} MPa ({s:.1f}); tube in torsion {r2['smax']:.1f} MPa ({tau:.1f})")
    return abs(r["umax"] / d - 1) < .03 and abs(r["smax"] / s - 1) < .08 and abs(r2["smax"] / tau - 1) < .08


if __name__ == "__main__":
    ok = validate()
    print("validation", "ok" if ok else "FAILED")
    for m in sys.argv[1:] or ("wheel", "body", "arm"):
        try:
            C = importlib.import_module(f"calc_{m}")
        except ImportError:
            continue
        for c in getattr(C, "fea_cases", lambda: [])():
            r = solve(c["shape"], c["mat"], c["fixed"], c["loads"], c.get("h", 4.0), c.get("skip"))
            good = r["sf"] >= c.get("sf", 1.5)
            ok &= good
            print(f"{m:6s} {c['name']:42s} max {r['smax']:6.1f} MPa at {r['at']}  99.5 % {r['s99']:6.1f}  deflection {r['umax']:.3f} mm  SF {r['sf']:.2f} {'ok' if good else 'LOW'}")
    sys.exit(0 if ok else 1)
