"""Raw scans from a recorded drive like autonomy/tools/scans.py, but with the faults that one leaves out.   cast.py <drive.npz> <folder> [as scans.py] [--glass] [--mixed] [--clock ms]
--glass  glass lets the beam through (the doors of the lobby, and windows put into every facade: 0.5 to 2.5 m above the ground, 2 m wide, every 3 m). A return comes from the
         pane only within 8 deg of straight on; of the other beams 30 % come back from a room behind it, 1 to 4 m deeper, and 70 % not at all.   ASSUMED, no data sheet
--mixed  the beam has a width: two more rays 0.15 deg beside it. Where their distances differ by 5 to 60 cm the point lies anywhere between; where by more, on one of them. ASSUMED
cast.py wheels <drive.npz> <folder>     only the angles of the two main wheels against the body, 100 Hz, in steps of 1/4096 of a turn (assumed): wheels.csv. They slip as the physics made them slip.
--clock  the IMU stamps are late by so many ms"""
import math
import os
import sys

if sys.argv[1] == "wheels":
    import shutil
    import numpy as np
    if os.path.exists(sys.argv[2][:-4] + ".load.csv"):             # what the tyres carry (drives.py with LIFT)
        shutil.copy(sys.argv[2][:-4] + ".load.csv", os.path.join(sys.argv[3], "load.csv"))
    z, c = np.load(sys.argv[2]), 2 * math.pi / 4096
    np.savetxt(os.path.join(sys.argv[3], "wheels.csv"), np.column_stack([z["t"], np.floor(z["q"][:, 7:9] / c) * c])[::5], "%.6f", ",", header="t,left,right", comments="")
    sys.exit()
CLOCK, GLASS, MIXED = 0.0, "--glass" in sys.argv, "--mixed" in sys.argv
for k in ("--glass", "--mixed"):
    if k in sys.argv:
        sys.argv.remove(k)
if "--clock" in sys.argv:
    i = sys.argv.index("--clock")
    CLOCK = float(sys.argv[i + 1]) * 1e-3
    del sys.argv[i:i + 2]
AUT = os.environ.setdefault("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "autonomy"))
sys.path.insert(0, os.path.join(AUT, "tools"))
import numpy as np  # noqa: E402
import scans as S  # noqa: E402

FLIP = np.array([1.0, -1.0, -1.0])


def cast(mj, m, d, q, G, L, g):
    mj.mj_multiRay(m, d, q, np.ascontiguousarray(G).ravel(), np.array([1, 1, 0, 0, 0, 0], np.uint8), 1, -1, g, L, None, len(L), S.REACH)


def panes(m, d, q, G, L, g, r):
    """Which hits lie on glass, and the cosine between beam and pane."""
    names = S.W.setdefault("glassy", None)
    if names is None:
        nm = [m.geom(i).name for i in range(m.ngeom)]
        names = S.W["glassy"] = (np.array([bool(n.startswith(("side_a", "side_b", "door_leaf"))) for n in nm] + [False]), np.array([n.startswith(("facade", "block")) for n in nm] + [False]))
    hit = np.flatnonzero((g >= 0) & (L > 0) & (names[0][g] | names[1][g]))
    if not len(hit):
        return hit, np.zeros(0)
    P = q + L[hit, None] * G[hit]
    R = d.geom_xmat[g[hit]].reshape(-1, 3, 3)
    u = np.einsum("nij,ni->nj", R, P - d.geom_xpos[g[hit]]) / np.maximum(m.geom_size[g[hit]], 1e-6)
    f = np.argmax(np.abs(u), 1)                                    # the face of the box that is hit
    n = R[np.arange(len(hit)), :, f]
    c = np.abs((n * G[hit]).sum(1))
    along = P[:, 0] * n[:, 1] - P[:, 1] * n[:, 0]
    up = P[:, 2] - (q[2] - 0.69)                                   # above the ground the robot stands on
    win = (np.abs(n[:, 2]) < 0.2) & (np.mod(along, 3.0) < 2.0) & (up > 0.5) & (up < 2.5)
    k = names[0][g[hit]] | win
    return hit[k], c[k]


def frame(a):
    """scans.frame with glass and mixed points; without both exactly the same numbers."""
    k, folder = a
    W = S.W
    z, m, d, mj = W["z"], W["m"], W["d"], W["mj"]
    r, r2 = np.random.default_rng((W["seed"], k)), np.random.default_rng((W["seed"], k, 1))
    t, az, el = S.rays(k)
    n = len(t)
    D = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
    E = D + W["noise"] * math.radians(0.15) * r.normal(size=D.shape)
    E /= np.linalg.norm(E, axis=1, keepdims=True)
    p, R = S.pose(t)
    o = p + R.apply([0.0, 0.0, W["up"]])
    beams = [R.apply(E * FLIP)]
    if MIXED:
        w = np.cross(E, r2.normal(size=E.shape))
        w *= math.radians(0.15) / np.linalg.norm(w, axis=1, keepdims=True)
        beams += [R.apply((E + s * w) * FLIP) for s in (1, -1)]
    dist, ok = np.zeros((len(beams), n)), np.zeros((len(beams), n), bool)
    for s in np.array_split(np.arange(n), S.SLICES):
        c = t[s[len(s) // 2]]
        i, j = min(int(np.searchsorted(z["t"], c)), len(z["t"]) - 1), min(int(np.searchsorted(z["tt"], c)), len(z["tt"]) - 1)
        d.qpos[:W["nq"]], d.qpos[W["nq"]:], d.mocap_pos[:] = z["q"][i], z["things"][j], z["people"][j]
        mj.mj_kinematics(m, d)
        q = o[s[len(s) // 2]]
        for b, B in enumerate(beams):
            L, g = np.zeros(len(s)), np.zeros(len(s), np.int32)
            cast(mj, m, d, q, B[s], L, g)
            good = (g >= 0) & (L > 0) & (W["kind"][g] != 3)
            if GLASS:
                h, c = panes(m, d, q, B[s], L, g, r2)
                thru = c < math.cos(math.radians(8))
                h = h[thru]
                L[h] += r2.uniform(1, 4, len(h))
                good[h] &= r2.random(len(h)) < 0.3
            ok[b, s] = good
            dist[b, s] = L - ((o[s] - q) * B[s]).sum(1)
    L, ok_ = dist[0], ok[0]
    if MIXED:
        X = np.where(ok, dist, np.nan)
        with np.errstate(all="ignore"):
            import warnings
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                lo, hi = np.nanmin(X, 0), np.nanmax(X, 0)
        e, u = hi - lo, r2.random(n)
        L = np.where((e > 0.05) & (e < 0.6), lo + u * e, np.where(e >= 0.6, np.where(u < 0.5, lo, hi), L))
        ok_ = np.isfinite(lo) & (ok_ | (u < 0.5))
        L = np.where(np.isfinite(L) & ok_, L, 0.0)
    ok_ = ok_ & (L > 0.1) & (r.random(n) > 0.02)
    L = L + W["noise"] * r.normal(0, 0.02, n)
    out = np.empty(int(ok_.sum()), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("time", "<f8")])
    P = D[ok_] * L[ok_, None]
    out["x"], out["y"], out["z"], out["time"] = *P.T, t[ok_]
    with open(os.path.join(folder, "lidar", f"{k:06d}.ply"), "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(out)}\nproperty float x\nproperty float y\nproperty float z\nproperty double time\nend_header\n").encode())
        f.write(out.tobytes())
    return len(out)


def imu(z, seed, noise, was=S.imu):
    X, b = was(z, seed, noise)
    X[:, 0] += CLOCK
    return X, b


if __name__ == "__main__":
    S.frame, S.imu = frame, imu
    S.main()
