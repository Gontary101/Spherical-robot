"""CAD masses -> simulator: mk3/out/mass_properties.json in the frames and units of sim/model.py (metres, kg m^2 about each
body's own centre of mass, coordinates in that MuJoCo body's frame, arms stowed)."""
import json

import numpy as np

from assemble import build, masses, write
from base import *


def entry(b, origin):
    c = (np.array(b["com_mm"]) - origin) * 1e-3
    return dict(mass=b["mass"], com=[round(float(x), 6) for x in c], I=[[round(float(x), 8) for x in r] for r in b["I_com_kgm2"]])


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
    json.dump(out, open(os.path.join(OUT, "mass_properties.json"), "w"), indent=1)
    for k, v in out.items():
        print(f"{k:7s} {v['mass']:6.3f} kg  com {np.round(np.array(v['com']) * 1e3, 1).tolist()} mm")
    below = -robot["com_mm"][2]
    print(f"centre of mass {below:.1f} mm below the axle (requirement >= {S.COM_BELOW_MIN}): {'ok' if below >= S.COM_BELOW_MIN else 'NOT MET'}")


if __name__ == "__main__":
    main()
