"""CAD masses for the simulator: mk3/out/mass_properties.json in the frames and units of sim/model.py (metres, kg m^2 about each
body's own centre of mass, coordinates in that MuJoCo body's frame, arms stowed).
The simulation does not read that file. It has its own table, MASS in sim/model.py, of the same form. Here both are compared; outside TOL this ends with an error, and
everything simulated with the table would have to be simulated again. With --table the file is printed in a form to paste there."""
import ast
import json

import numpy as np
from scipy.linalg import eigh

from assemble import build, masses, write
from base import *

TOL = dict(robot=0.3, com=1.5, inertia=0.03, wheel=0.1)               # kg; mm along x and z; share, body without wheels and arms; kg


def entry(b, origin):
    c = (np.array(b["com_mm"]) - origin) * 1e-3
    return dict(mass=b["mass"], com=[round(float(x), 6) for x in c], I=[[round(float(x), 8) for x in r] for r in b["I_com_kgm2"]])


def table():
    """MASS of sim/model.py, read without starting the simulation."""
    with open(os.path.join(HERE, "..", "sim", "model.py")) as source:
        module = ast.parse(source.read())
    for n in module.body:
        if isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "MASS":
            return eval(compile(ast.Expression(n.value), "MASS", "eval"), {"__builtins__": {}, "dict": dict})
    return None


def inertia_matrix(values):
    """Moment tensor about the body's centre, in the stowed body frame."""
    I = np.asarray(values, dtype=float)
    if I.shape == (3,):
        I = np.diag(I)
    if I.shape != (3, 3) or not np.isfinite(I).all() or not np.allclose(I, I.T, rtol=0, atol=1e-12):
        raise ValueError("expected a finite symmetric 3 by 3 inertia tensor")
    moments = np.linalg.eigvalsh(I)
    if moments[0] <= 0 or moments[2] > moments[0] + moments[1] + 1e-12:
        raise ValueError(f"unphysical principal moments: {moments}")
    return I


def worst_axis(cad, sim):
    """Extrema of (u.T @ cad @ u) / (u.T @ sim @ u) occur at generalized eigenvectors.
    This also bounds the relative rotational energy error at any fixed angular velocity.
    """
    ratios, axes = eigh(cad, sim)
    i = np.argmax(abs(ratios - 1))
    u = axes[:, i]
    return u / np.linalg.norm(u), abs(ratios[i] - 1)


def compare(cad, sim, at):
    """at: where the origin of each body's frame is, mm. Returns what is outside TOL."""
    def whole(t):
        m = np.array([t[k]["mass"] for k in at])
        c = np.array([t[k]["com"] for k in at]) * 1e3
        if m.shape != (len(at),) or c.shape != (len(at), 3) or not (np.isfinite(m).all() and (m > 0).all() and np.isfinite(c).all()):
            raise ValueError("invalid body mass or centre of mass")
        return m.sum(), (c + np.array(list(at.values()))).T @ m / m.sum()
    (mc, cc), (ms, cs) = whole(cad), whole(sim)
    Ic, Is = (inertia_matrix(t["base"]["I"]) for t in (cad, sim))
    rows = [("whole robot, kg", mc, ms, abs(mc - ms), TOL["robot"])] + [(f"centre of mass, {a}, mm", cc[i], cs[i], abs(cc[i] - cs[i]), TOL["com"]) for i, a in ((0, "x"), (2, "z"))]
    rows += [(f"moment of inertia of the body about {a}, kg m2", x, y, abs(x / y - 1), TOL["inertia"]) for a, x, y in zip("xyz", Ic.diagonal(), Is.diagonal())]
    u, error = worst_axis(Ic, Is)
    print("worst unit axis for body inertia (x, y, z):", np.round(u, 6))
    rows += [("body inertia about worst axis, kg m2", u @ Ic @ u, u @ Is @ u, error, TOL["inertia"])]
    rows += [(f"{k}, kg", cad[k]["mass"], sim[k]["mass"], abs(cad[k]["mass"] - sim[k]["mass"]), TOL["wheel"]) for k in ("wheelL", "wheelR")]
    rows += [(f"{k}, kg", cad[k]["mass"], sim[k]["mass"], 0.0, 0.0) for k in at if k[:3] in ("arm", "tip")]         # for information, they are in the whole
    print(f"\n{'':48s}{'CAD':>9s}{'MASS':>9s}{'apart':>9s}{'allowed':>9s}")
    bad = []
    for n, x, y, d, t in rows:
        # The generalized eigensolve can move an exact boundary by a few ulps.
        outside = d > t and not math.isclose(d, t, rel_tol=0, abs_tol=1e-14)
        if outside:
            bad.append(n)
        f = "{:9.1%}" if "inertia" in n else "{:9.3f}"
        print(f"{n:48s}{x:9.3f}{y:9.3f}" + (f.format(d) + f.format(t) + ("   OUTSIDE" if outside else "") if t else ""))
    return bad


def main():
    parts, joints, links = build()
    write(parts, joints, links)
    mp, B, robot = masses(parts)
    ya = sum(S.ARM_Y) / 2
    st = math.radians(S.STOW_DEG)
    piv = {1: np.array([S.PIVOT_X, ya, S.PIVOT_Z]), -1: np.array([-S.PIVOT_X, -ya, S.PIVOT_Z])}
    tip = {k: piv[k] + S.ARM_L * np.array([k * math.cos(st), 0, math.sin(st)]) for k in (1, -1)}
    base = combine([mp[p.name] for p in parts if p.body in ("base", "mast")])
    O = np.zeros(3)
    out = dict(base=entry(base, O), wheelL=entry(B["wheelL"], O), wheelR=entry(B["wheelR"], O), armF=entry(B["armF"], piv[1]), armR=entry(B["armR"], piv[-1]),
               tip=entry(B["tipF"], tip[1]), tipR=entry(B["tipR"], tip[-1]), robot=dict(mass=robot["mass"], com=[c * 1e-3 for c in robot["com_mm"]]))
    with open(os.path.join(OUT, "mass_properties.json"), "w") as stream:
        json.dump(out, stream, indent=1)
    if "--table" in sys.argv:
        print("MASS = {\n" + "\n".join(f'    "{k}": dict(' + ", ".join(f"{a}={b}" for a, b in v.items()) + ")," for k, v in out.items() if k != "robot") + "\n}")
    for k, v in out.items():
        print(f"{k:7s} {v['mass']:6.3f} kg  com {np.round(np.array(v['com']) * 1e3, 1).tolist()} mm")
    below = -robot["com_mm"][2]
    print(f"centre of mass {below:.1f} mm below the axle (requirement >= {S.COM_BELOW_MIN}): {'ok' if below >= S.COM_BELOW_MIN else 'NOT MET'}")
    sim = table()
    bad = compare(out, sim, dict(base=O, wheelL=O, wheelR=O, armF=piv[1], armR=piv[-1], tip=tip[1], tipR=tip[-1])) if sim else ["there is no table MASS in sim/model.py"]
    bad += ["centre of mass too high"] * (below < S.COM_BELOW_MIN)
    print("CAD and the simulation mass table agree within tolerance" if not bad else "NOT THE SIMULATION'S MASSES: " + "; ".join(bad))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
