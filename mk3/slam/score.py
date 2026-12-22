"""Scoring: the ONLY file here that opens the truth.   score.py odom <folder> <est.npz> ...
Drift as in the KITTI benchmark: over every piece of 10, 50, 100, 200 m of the way, the error of the relative movement, in % of its length and in degrees."""
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp


def truth(folder):
    """Function: times -> true poses of the body (n, 4, 4)."""
    B = np.load(os.path.join(folder, "truth_body.npy"))
    rot = Slerp(B[:, 0], Ro.from_quat(B[:, [5, 6, 7, 4]]))

    def f(t):
        t = np.clip(t, B[0, 0], B[-1, 0])
        T = np.tile(np.eye(4), (len(t), 1, 1))
        T[:, :3, :3], T[:, :3, 3] = rot(t).as_matrix(), np.stack([np.interp(t, B[:, 0], B[:, i]) for i in (1, 2, 3)], 1)
        return T
    return f


def inv(T):
    R = np.swapaxes(T[..., :3, :3], -1, -2)
    O = np.zeros_like(T)
    O[..., :3, :3], O[..., 3, 3] = R, 1
    O[..., :3, 3] = -(R @ T[..., :3, 3:])[..., 0]
    return O


def ang(R):
    return np.degrees(Ro.from_matrix(R).magnitude())


def drift(E, G, lengths=(10, 50, 100, 200)):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]
    out = {}
    for L in lengths:
        i = np.arange(0, len(s), 5)
        j = np.searchsorted(s, s[i] + L)
        i, j = i[j < len(s)], j[j < len(s)]
        if len(i) < 5:
            continue
        D = inv(inv(G[i]) @ G[j]) @ (inv(E[i]) @ E[j])
        up = G[j][:, 2, :3]                                        # the vertical in the body
        w = Ro.from_matrix(D[:, :3, :3]).as_rotvec(degrees=True)
        e = np.linalg.norm(D[:, :3, 3], axis=1)
        out[L] = dict(pct=100 * e.mean() / L, pct95=100 * np.percentile(e, 95) / L, rms=float(np.sqrt((e ** 2).mean())), deg=ang(D[:, :3, :3]).mean(), yaw_rms=float(np.sqrt(((w * up).sum(1) ** 2).mean())),
                      yaw_mean=float((w * up).sum(1).mean()), z_rms=float(np.sqrt(((D[:, :3, 3] * up).sum(1) ** 2).mean())))
    return out, s


def odom(folder, files):
    f = truth(folder)
    for n in files:
        z = np.load(n)
        E, t = z["T"], z["t"]
        k = t > t[0] + 1.0                                         # it drops onto its wheels at first
        E, t = E[k], t[k]
        best = min(((np.linalg.norm((np.diff(E[:, :3, 3], axis=0)), axis=1) - np.linalg.norm(np.diff(f(t + d)[:, :3, 3], axis=0), axis=1)).std(), d) for d in np.arange(-0.12, 0.121, 0.01))
        G = f(t)
        d, s = drift(E, G)
        A = G[0] @ inv(E[0])
        P = A @ E
        e = P[:, :3, 3] - G[:, :3, 3]
        tilt = np.degrees(np.arccos(np.clip((P[:, 2, :3] * G[:, 2, :3]).sum(1), -1, 1)))
        print(f"{os.path.basename(n):28s} {str(z['method'])[:40]:40s} {s[-1]:5.0f} m  end off {np.linalg.norm(e[-1]):6.2f} m ({100 * np.linalg.norm(e[-1]) / s[-1]:.2f} %, z {e[-1, 2]:+.2f})  tilt end {tilt[-1]:.2f}  "
              f"ms {np.mean(z['ms']):.0f}/{np.percentile(z['ms'], 99):.0f}  stamp {best[1] * 1e3:+.0f} ms")
        for L, r in d.items():
            print(f"      {L:4d} m: {r['pct']:.2f} % (95 %: {r['pct95']:.2f})  {r['deg'] * 100 / L:.2f} deg/100 m  yaw rms {r['yaw_rms']:.2f} mean {r['yaw_mean']:+.2f} deg  z rms {r['z_rms']:.3f} m")


if __name__ == "__main__":
    dict(odom=odom)[sys.argv[1]](sys.argv[2], sys.argv[3:])
