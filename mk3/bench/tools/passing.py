"""Do the arms ever touch while they pass each other?   passing.py n first_seed procs [stall] [flat]
n times out of the ball and back into it, noisy sensors: level to 5 deg in any direction, 0 or 4 kg, friction 0.5 to 0.9, one arm up to 30 % slower
(stall: it sticks for up to 1.5 s somewhere on its way; flat: up to 2 deg, steeper it does not fold). One line each, the sums last."""
import importlib.util
import json
import math
import multiprocessing as mp
import os
import sys

import numpy as np

_s = importlib.util.spec_from_file_location("bll", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "lowlevel.py"))
B = importlib.util.module_from_spec(_s)
_s.loader.exec_module(B)

STALL, STEEP = "stall" in sys.argv, 1.8 if "flat" in sys.argv else 5


def one(seed):
    g = np.random.default_rng(seed)
    a, yaw, mu, cargo, arm, slow = g.uniform(0, STEEP), g.uniform(-180, 180), g.uniform(0.5, 0.9), g.choice(["", "drawers", "bay"]), g.choice(["armF", "armR"]), g.uniform(0, 0.3)
    late = (str(arm), LLR * (1 - slow), *((g.uniform(0.1, 2.4), g.uniform(0.5, 1.5)) if STALL else ()))
    L = B.run([(0.5, 0, 0), (9.0, 0, 0, False, "unfold"), (9.0, 0, 0, False, "fold")], B.WD.slope(a), standing=False, yaw=math.radians(yaw), mu=mu, cargo=str(cargo) or None, noise=True, seed=seed, late=late)
    m, t = L["mode"].astype(int), L["t"]
    i = int(9.5 / B.DT)
    d, b = np.flatnonzero(m[:i] == B.MODES.index("drive")), np.flatnonzero(m[i:] == B.MODES.index("ball"))
    f = lambda n, a: (float(t[n[0]] - t[a]) if len(n) else math.nan)
    return seed, a, yaw, mu, str(cargo), *late[:2], *[x for x in late[2:]], f(d, int(0.5 / B.DT)), f(b + i, i), 1e3 * L["meet"].max(), 1e3 * L["air"].min(), B.passing(L.a), np.degrees(np.abs(L["lean"]).max()), float(np.hypot(L["x"] - L["x"][0], L["y"] - L["y"][0]).max())


LLR = B.LL.LowLevel.ARM_RATE
if __name__ == "__main__":
    n, s0, J = map(int, sys.argv[1:4])
    with mp.Pool(J) as P:
        R = []
        for r in P.imap_unordered(one, range(s0, s0 + n)):
            R.append(r); print("#%d %.1f deg yaw %4.0f mu %.2f %s %s %.2f rad/s" % r[:7], *("%.2f" % v for v in r[7:-7]), "| out %.1f s, in %.1f s | touch %.1f mm, air %.1f mm, way left %.0f mm | leans %.0f deg, moved %.2f m" % r[-7:], flush=True)
    Q = np.array([r[-7:] for r in R])
    print("%d out, %d in of %d | touched in %d | least air %.1f mm, least way left %.0f mm | out %.1f s (longest %.1f), in %.1f (%.1f) | moved up to %.2f m" % (
        np.isfinite(Q[:, 0]).sum(), np.isfinite(Q[:, 1]).sum(), n, (Q[:, 2] > 0).sum(), Q[:, 3].min(), Q[:, 4].min(), np.nanmedian(Q[:, 0]), np.nanmax(Q[:, 0]), np.nanmedian(Q[:, 1]), np.nanmax(Q[:, 1]), Q[:, 6].max()))
    json.dump(R, open("passing_%d%s.json" % (s0, "s" if STALL else ""), "w"))
