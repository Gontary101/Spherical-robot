"""Scoring: the ONLY file here that opens the truth.   score.py odom|model <folder> <est.npz> ...
Drift as in the KITTI benchmark: over every piece of 10, 50, 100, 200 m of the way, the error of the relative movement, in % of its length and in degrees."""
import os
import re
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


def lay(E0, G0):
    """The movement that lays the first pose of the estimate on the true one: place and heading ONLY. A map that is not level stays not level."""
    a = np.arctan2(G0[1, 0], G0[0, 0]) - np.arctan2(E0[1, 0], E0[0, 0])
    A = np.eye(4)
    A[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    A[:3, 3] = G0[:3, 3] - A[:3, :3] @ E0[:3, 3]
    return A


def lean(z, f):
    """How far 'up' as the odometry gave it at the time was off true gravity (deg), without any alignment: after 5, 20, 60 s and the largest from 20 s on."""
    t = z["t"]
    a = np.degrees(np.arccos(((z["up"] if "up" in z else z["T"][:, 2, :3]) * f(t)[:, 2, :3]).sum(1).clip(-1, 1)))
    at = lambda s: a[min(np.searchsorted(t, t[0] + s), len(t) - 1)]  # noqa: E731
    late = a[t >= t[0] + 20]
    return dict(a0=a[0], a5=at(5), a20=at(20), a60=at(60), rms=np.sqrt((late ** 2).mean()), max=late.max())


def slip(t, E, G, s=2.0):
    """Error of the movement within s seconds, from every scan on: level and height (m). What pulls the rolling map out of shape."""
    j = np.searchsorted(t, t + s)
    i = np.flatnonzero(j < len(t))
    e = (G[i][:, :3, :3] @ (inv(inv(G[i]) @ G[j[i]]) @ inv(E[i]) @ E[j[i]])[:, :3, 3:])[..., 0]
    return t[i], np.linalg.norm(e[:, :2], axis=1), np.abs(e[:, 2])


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
        if not os.path.exists(n):
            print(f"{n}: MISSING")
            continue
        z = np.load(n)
        E, t = z["T"], z["t"]
        k = t > t[0] + 1.0                                         # it drops onto its wheels at first
        E, t = E[k], t[k]
        best = min(((np.linalg.norm((np.diff(E[:, :3, 3], axis=0)), axis=1) - np.linalg.norm(np.diff(f(t + d)[:, :3, 3], axis=0), axis=1)).std(), d) for d in np.arange(-0.12, 0.121, 0.01))
        G = f(t)
        d, s = drift(E, G)
        A = lay(E[0], G[0])
        P = A @ E
        e = P[:, :3, 3] - G[:, :3, 3]
        print(f"{os.path.basename(n):28s} {str(z['method'])[:40]:40s} {s[-1]:5.0f} m  end off {np.linalg.norm(e[-1]):6.2f} m ({100 * np.linalg.norm(e[-1]) / s[-1]:.2f} %, z {e[-1, 2]:+.2f})  "
              f"ms {np.mean(z['ms']):.0f}/{np.percentile(z['ms'], 99):.0f}  stamp {best[1] * 1e3:+.0f} ms")
        g = lean(z, f)
        print(f"      LEAN against gravity: start {g['a0']:.2f}, after 5 s {g['a5']:.2f}, 20 s {g['a20']:.2f}, 60 s {g['a60']:.2f}, from 20 s on rms {g['rms']:.2f} max {g['max']:.2f} deg")
        for L, r in d.items():
            print(f"      {L:4d} m: {r['pct']:.2f} % (95 %: {r['pct95']:.2f})  {r['deg'] * 100 / L:.2f} deg/100 m  yaw rms {r['yaw_rms']:.2f} mean {r['yaw_mean']:+.2f} deg  z rms {r['z_rms']:.3f} m")


def model(folder, files):
    """How the error grows with the way, for simworld.Odometry: rms over all pieces of a length, position level and upright, heading, tilt; and the jitter from scan to scan."""
    f = truth(folder)
    for n in files:
        if not os.path.exists(n):
            print(f"{n}: MISSING")
            continue
        z = np.load(n)
        E, t = z["T"][z["t"] > z["t"][0] + 1], z["t"][z["t"] > z["t"][0] + 1]
        G = f(t)
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]
        D = inv(inv(G[:-1]) @ G[1:]) @ (inv(E[:-1]) @ E[1:])
        P = lay(E[0], G[0]) @ E
        g = lean(z, f)
        print(f"{os.path.basename(n):26s} jitter {1e3 * np.sqrt((D[:, :3, 3] ** 2).mean()) / 2 ** 0.5:.1f} mm {np.sqrt((Ro.from_matrix(D[:, :3, :3]).as_rotvec(degrees=True) ** 2).mean()) / 2 ** 0.5:.3f} deg per axis; lean from 20 s on rms {g['rms']:.2f} max {g['max']:.2f} deg")
        j = np.searchsorted(s, s + 3)
        i = np.flatnonzero(j < len(s))
        j = j[i]
        m = inv(G[i]) @ G[j]
        i, j = i[np.abs(m[:, 0, 3]) > 2.9], j[np.abs(m[:, 0, 3]) > 2.9]          # straight pieces of 3 m
        g, e = (inv(G[i]) @ G[j])[:, :3, 3], (inv(E[i]) @ E[j])[:, :3, 3]
        q = 100 * (e - g) * np.sign(g[:, :1]) / 3
        print(f"      straight pieces of 3 m, error seen from the body: ahead {q[:, 0].mean():+.2f}, left {q[:, 1].mean():+.2f}, up {q[:, 2].mean():+.2f} % always the same; scatter {q[:, 0].std():.2f} {q[:, 1].std():.2f} {q[:, 2].std():.2f} %")
        for L in (1, 3, 10, 30, 100, 300):
            j = np.searchsorted(s, s + L)
            i = np.flatnonzero(j < len(s))[::3]
            if len(i) < 20:
                continue
            j = j[i]
            a = lambda T: np.arctan2(T[:, 1, 0], T[:, 0, 0])       # noqa: E731
            yaw = np.degrees(np.angle(np.exp(1j * (a(P[j]) - a(P[i]) - a(G[j]) + a(G[i])))))
            c = a(G[i]) - a(P[i])                                  # both pieces laid on each other at their beginning, heading only
            d, g = P[j, :3, 3] - P[i, :3, 3], G[j, :3, 3] - G[i, :3, 3]
            e = np.stack([np.cos(c) * d[:, 0] - np.sin(c) * d[:, 1] - g[:, 0], np.sin(c) * d[:, 0] + np.cos(c) * d[:, 1] - g[:, 1]], 1)
            print(f"      {L:4d} m: level {np.sqrt((e ** 2).sum(1).mean()):.4f} m  upright {np.sqrt(((d - g)[:, 2] ** 2).mean()):.4f} m  heading {np.sqrt((yaw ** 2).mean()):.3f} deg")


def table(folder, files):
    """One line per run, for the README."""
    f = truth(folder)
    print("| run | way, time | off at the end | farthest off | over 10 m (95 %) | over 100 m (95 %) | heading rms, deg/100 m | heading, largest, deg | tilt after 5 / 20 / 60 s / largest from 20 s on, deg | ms per scan, median / 99 % |")
    for n in files:
        z = np.load(n)
        k = z["t"] > z["t"][0] + 1
        E, t = z["T"][k], z["t"][k]
        G = f(t)
        d, s = drift(E, G, (10, 100))
        d.setdefault(100, dict.fromkeys(d[10], float('nan')))
        P = lay(E[0], G[0]) @ E
        e = np.linalg.norm(P[-1, :3, 3] - G[-1, :3, 3])
        a = lambda T: np.unwrap(np.arctan2(T[:, 1, 0], T[:, 0, 0]))  # noqa: E731
        h = np.degrees(a(P) - a(G))
        g = lean(z, f)
        w = np.linalg.norm((P - G)[:, :2, 3], axis=1)
        print(f"| {os.path.basename(n)[:-4]} | {s[-1]:.0f} m, {t[-1] - t[0]:.0f} s | {e:.2f} m = {100 * e / s[-1]:.2f} % | {w.max():.2f} m | {d[10]['pct']:.2f} ({d[10]['pct95']:.2f}) % | {d[100]['pct']:.2f} ({d[100]['pct95']:.2f}) % | "
              f"{d[100]['yaw_rms']:.2f} | {np.abs(h).max():.2f} | {g['a5']:.2f} / {g['a20']:.2f} / {g['a60']:.2f} / {g['max']:.2f} | {np.median(z['ms']):.0f} / {np.percentile(z['ms'], 99):.0f} |")


def slips(folder, files):
    """slips <folder> <est.npz>[:from:to] ...: slip within 2 s, in mm; with from:to only for the pieces that begin in that time (s from the start)."""
    f = truth(folder)
    for n in files:
        n, *w = n.split(":")
        z = np.load(n)
        t, a, b = slip(z["t"], z["T"], f(z["t"]))
        k = (t - z["t"][0] >= float(w[0])) & (t - z["t"][0] <= float(w[1])) if w else t >= t[0] + 20
        print(f"{os.path.basename(n):30s} {' to '.join(w) or 'from 20 s on'}: slip within 2 s, median / 95 % / 99 % / largest: level {' / '.join('%.0f' % (1e3 * v) for v in (*np.percentile(a[k], [50, 95, 99]), a[k].max()))} mm, "
              f"height {' / '.join('%.0f' % (1e3 * v) for v in (*np.percentile(b[k], [50, 95, 99]), b[k].max()))} mm")


def calm(folder, files):
    """Drives in which hands took the robot (load.csv): drift and slip only where nobody touched it: windows of 10, 30, 100 m and of 2 s without a time in which the tyres carried less than 60 N for 0.25 s (1 s before to 4 s
    after it). And the largest slips, one per place: second, size."""
    f = truth(folder)
    q = np.loadtxt(os.path.join(folder, "load.csv"), delimiter=",", skiprows=1) if os.path.exists(os.path.join(folder, "load.csv")) else np.zeros((0, 3))
    up = np.flatnonzero(np.diff(np.r_[0, q[:, 1:].sum(1) < 60, 0]))
    away = [(q[a, 0] - 1, q[b - 1, 0] + 4) for a, b in zip(up[::2], up[1::2]) if q[b - 1, 0] - q[a, 0] > 0.25]
    for n in files:
        z = np.load(n)
        t, E = z["t"], z["T"]
        G, bad = f(t), np.zeros(len(t))
        for a, b in away:
            bad[(t >= a) & (t <= b)] = 1
        bad[t < t[0] + 5] = 1
        c, s = np.r_[0, np.cumsum(bad)], np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]
        out = []
        for L in (10, 30, 100):
            i = np.arange(0, len(s), 5)
            j = np.searchsorted(s, s[i] + L)
            i, j = i[j < len(s)], j[j < len(s)]
            k = c[j + 1] == c[i]
            i, j = i[k], j[k]
            e = np.linalg.norm((inv(inv(G[i]) @ G[j]) @ inv(E[i]) @ E[j])[:, :3, 3], axis=1)
            out.append(f"over {L} m {100 * e.mean() / L:.2f} ({100 * np.percentile(e, 95) / L:.2f}) % of {len(e)}" if len(e) > 5 else f"over {L} m -")
        t1, a, b = slip(t, E, G)
        j = np.searchsorted(t, t1 + 2.0)
        k = c[np.minimum(j + 1, len(t))] == c[np.searchsorted(t, t1)]
        t1, a, big = t1[k], a[k], []
        left = a.copy()
        while len(big) < 8 and left.max() > 0.05:
            m = int(np.argmax(left))
            big.append(f"{t1[m] - t[0]:.0f} s {1e3 * a[m]:.0f}")
            left[np.abs(t1 - t1[m]) < 5] = 0
        print(f"{os.path.basename(n):26s} {', '.join(out)}; slip within 2 s, 50 / 95 / 99 % / largest {' / '.join('%.0f' % (1e3 * v) for v in (*np.percentile(a, [50, 95, 99]), a.max()))} mm; above 50 mm: {', '.join(big) or 'none'}; "
              f"ms per scan {np.median(z['ms']):.0f} / {np.percentile(z['ms'], 99):.0f}" + (f", of one core {np.median(z['cpu']):.0f} / {np.percentile(z['cpu'], 99):.0f}" if "cpu" in z.files else ""))


def events(folder, files):
    """The count of the cut: score.py events <folder> <what drives.py printed> <keyframes.npz> <out.npz of slam.py> ... Per event: when it was noticed (from being taken up; 'late' is counted by hand from the marks in the README), how far off
    the pose was that it still believed in until then, after how many metres and seconds from the last cut it knew its place in the old map again, how far off it was at that moment and at most until the next event. Then the cuts that
    belong to no event (later than 5 s after it was let go) and the false loops."""
    f, log = truth(folder), re.findall(r"^([\d.]+) s: (taken up .*|let go|pushed.*)$", open(files[0]).read(), re.M)
    ev = []
    for a, w in log:
        if w.startswith("taken"):
            ev.append([float(a), float(a), w.replace("taken up ", "")])
        elif w.startswith("push"):
            ev.append([float(a) - 0.2, float(a), w])
        else:
            ev[-1][1] = float(a)
    for n, m in zip(files[1::2], files[2::2]):
        k, z = np.load(n), np.load(m)
        t, G, P, sure = z["t"], f(z["t"]), None, z["sure"].astype(bool)
        P = lay(z["live"][0], G[0]) @ z["live"]
        e, way, used = np.linalg.norm((P - G)[:, :3, 3], axis=1), z["way"], np.zeros(len(k["anew"]), bool)
        T, tk = k["T"], k["t"]
        print(f"{os.path.basename(m)}: false loops {sum((np.linalg.norm(x[:3, 3]) > 0.5 or ang(x[:3, :3]) > 5) for x in inv(inv(G[z['taken'][:, 0].astype(int)]) @ G[z['taken'][:, 1].astype(int)]) @ z['taken_D']) if len(z['taken']) else 0} of {len(z['taken'])}")
        for i, (a, b, w) in enumerate(ev):
            end = ev[i + 1][0] if i + 1 < len(ev) else np.inf
            c = np.flatnonzero((k["anew"] >= a) & (k["anew"] < b + 5))
            used[c] = True
            g = f(np.array([a, b]))
            head = f"   {a:6.1f} s {w}, in truth {np.linalg.norm((g[1] - g[0])[:3, 3]):.1f} m: "
            if not len(c):
                j = (t > b) & (t < end)
                print(head + f"NOT NOTICED, afterwards {'at most %.2f m off' % e[j & sure].max() if (j & sure).any() else 'it did not know its place anyway'}")
                continue
            first = k["anew"][c[0]]
            q = np.searchsorted(tk, [a, first - 1e-6]).clip(0, len(tk) - 1)
            bad = np.linalg.norm((inv(inv(f(tk[q[:1]])[0]) @ f(tk[q[1:]])[0]) @ inv(T[q[0]]) @ T[q[1]])[:3, 3])
            last = k["anew"][(k["anew"] >= a) & (k["anew"] < end)][-1]
            j = np.flatnonzero((t >= last - 1e-6) & (t < end))
            y = j[sure[j]]
            part = lambda x: np.searchsorted(z["gaps"], x, "right")  # noqa: E731
            by = int(sum(bool(part(int(r[0])) != part(int(r[1])) == part(y[0]) and r[1] <= y[0]) for r in z["taken"])) if len(y) else 0
            i0 = max(int(np.searchsorted(t, a)) - 1, 0)            # by how much the joining itself is wrong: the way from before the event to there
            own = np.linalg.norm((inv(inv(G[i0]) @ G[y[0]]) @ inv(P[i0]) @ P[y[0]])[:3, 3]) if len(y) else 0.0
            print(head + f"noticed after {first - a:.1f} s ({k['why'][c[0]]}), pose until then {bad:.2f} m off; last cut {last - b:+.1f} s from being let go; " + (
                f"knew its place again after {way[y[0]] - way[j[0]]:.1f} m, {t[y[0]] - last:.0f} s, by {by} loop{'s' * (by > 1)}, {'the joining %.2f m wrong, ' % own if sure[i0] else ''}with all drift since the start {e[y[0]]:.2f} m off, at most {e[y].max():.2f} m until the next" if len(y) else
                f"did not find its place within {way[j[-1]] - way[j[0]]:.0f} m, {t[j[-1]] - last:.0f} s, and said so" if len(j) else "no keyframe until the next"))
        print("   cuts that belong to no event: " + (", ".join(f"{a - t[0]:.1f} s {w}" for a, w, u in zip(k["anew"], k["why"], used) if not u) or "none") + f"; while it says that it knows its place: at most {e[sure].max():.2f} m off")


def holds(folder, files):
    """holds <folder> <est.npz>[:from:to] ...: how far a fixed point 0.8 m from the robot moves in the odometry frame within 2 to 40 s (level, in mm; the worst of 16 directions), by what the robot does:
    standing (slower than 0.02 m/s and 1 deg/s over the whole time) or creeping (up to 0.35 m/s). For the edge of a drop that the body hides."""
    f = truth(folder)
    p = np.array([(0.8 * np.cos(a), 0.8 * np.sin(a), 0, 1) for a in np.arange(16) * np.pi / 8]).T
    for n in files:
        n, *w = n.split(":")
        z = np.load(n)
        t, E = z["t"], z["T"]
        G, a, b = f(t), t[0] + float(w[0]) if w else t[0] + 20, t[0] + float(w[1]) if w else np.inf
        v = np.r_[0, np.linalg.norm(np.diff(G[:, :2, 3], axis=0), axis=1)] / 0.1 / 0.02 + np.r_[0, ang(np.swapaxes(G[:-1, :3, :3], 1, 2) @ G[1:, :3, :3])] / 0.1 / 1.0
        for name, lo, hi in (("standing", 0, 1), ("creeping", 1, 400)):
            row = []
            for s in (2, 5, 10, 20, 40):
                j = np.searchsorted(t, t + s)
                i = np.flatnonzero((j < len(t)) & (t >= a) & (t + s <= b))
                if len(i):                                         # what it does most of the time decides
                    m = np.array([np.median(v[x:y]) for x, y in zip(i, j[i])])
                    i = i[(m >= lo) & (m < hi)]
                if not len(i):
                    row.append(f"{s} s -")
                    continue
                e = ((inv(G[i]) @ G[j[i]] - inv(E[i]) @ E[j[i]]) @ p)[:, :2]     # the same point, held in the body at the end, seen from the start
                e = np.linalg.norm(e, axis=1).max(1) * 1e3
                row.append(f"{s} s {np.median(e):.0f} / {np.percentile(e, 95):.0f} / {e.max():.0f}")
            print(f"{os.path.basename(n):26s} {name}: " + ", ".join(row))


def loops(folder, files):
    """Loop closure. A loop is FALSE when the movement it claims is more than 0.5 m or 5 deg off the truth. Possible: pieces that truly lie within 5 m of an older one, any heading.
    Two passes: every pair of keyframes of different passes within 3 m of each other; their error against each other is what makes walls double."""
    f = truth(folder)
    for n in files:
        z = np.load(n)
        G, way = f(z["t"]), z["way"]

        def bad(rows, D):
            e = inv(inv(G[rows[:, 0].astype(int)]) @ G[rows[:, 1].astype(int)]) @ D
            return (np.linalg.norm(e[:, :3, 3], axis=1) > 0.5) | (ang(e[:, :3, :3]) > 5), np.linalg.norm(e[:, :3, 3], axis=1)
        out = []
        for name in ("odo", "live", "T"):
            P = lay(z[name][0], G[0]) @ z[name]
            e = np.linalg.norm((P - G)[:, :3, 3], axis=1)
            i, j = np.triu_indices(len(G), 1)
            k = (np.abs(way[i] - way[j]) > 25) & (np.linalg.norm(G[i, :2, 3] - G[j, :2, 3], axis=1) < 3) & (np.abs(G[i, 2, 3] - G[j, 2, 3]) < 1)
            i, j = i[k], j[k]
            w = np.linalg.norm((inv(inv(G[i]) @ G[j]) @ (inv(P[i]) @ P[j]))[:, :3, 3], axis=1) if len(i) else np.zeros(1)
            out.append(f"{name}: end {e[-1]:.2f} max {e.max():.2f} m, passes {np.median(w):.2f} ({np.percentile(w, 95):.2f}) m, over 0.15 m {100 * (w > 0.15).mean():.0f} %")
        nf = lambda a: (0, 0, 0.0) if not len(z[a]) else (len(z[a]), int(bad(z[a], z[a + "_D"])[0].sum()), float(np.median(bad(z[a], z[a + "_D"])[1])))  # noqa: E731
        a, b, c = nf("loops")
        L_ = z["log"]
        ok = L_[:, 6] > 0 if len(L_) else np.zeros(0, bool)
        fb = bad(L_, z["log_D"])[0] if len(L_) else ok
        q = np.arange(0, way[-1], 5.0)
        kq = np.searchsorted(way, q).clip(0, len(way) - 1)
        can = sum(bool((np.linalg.norm(G[kq[m], :3, 3] - G[way < way[kq[m]] - 25][:, :3, 3], axis=1) < 5).any()) if (way < way[kq[m]] - 25).any() else False for m in range(len(kq)))
        print(f"{os.path.basename(n):30s} {way[-1]:4.0f} m  loops taken {nf('taken')[0]}, FALSE {nf('taken')[1]} (at the end still in: {b}); thrown out again, right and false: {nf('taken')[0] - a}; off {100 * c:.0f} cm; possible {can}; looked at {len(L_)}: passed the single test {int(ok.sum())} of which false {int((ok & fb).sum())}; "
              f"waiting at the end {nf('waiting')[0]} ({nf('waiting')[1]} false)")
        for o in out:
            print("      " + o)
        if "gaps" in z.files and len(z["gaps"]):                   # what happened at the cuts
            g, P, s = z["gaps"], lay(z["live"][0], G[0]) @ z["live"], z["sure"]
            e = np.linalg.norm((P - G)[:, :3, 3], axis=1)
            for a, b in zip(g, [*g[1:], len(G)]):
                k = np.flatnonzero(s[a:b])
                if a >= len(G):
                    print("      a last cut, and no keyframe after it")
                    continue
                print(f"      cut at {z['t'][a] - z['t'][0]:.1f} s, way {way[a]:.0f} m, {b - a} keyframes until the next: " + (f"joined again after {way[a + k[0]] - way[a]:.1f} m, {z['t'][a + k[0]] - z['t'][a]:.0f} s, then {e[a + k[0]]:.2f} m off"
                      if len(k) else "not joined before the next cut or the end"))
            print(f"      while it says it knows where it is: at most {e[s].max():.2f} m off")
            if "firm" in z.files:
                s = z["firm"]
                print("      sure (not only provisionally) after " + ", ".join(f"{way[a + k[0]] - way[a]:.1f} m, {z['t'][a + k[0]] - z['t'][a]:.0f} s" if len(k) else "-" for k in (np.flatnonzero(s[a:b]) for a, b in zip(g, [*g[1:], len(G)]))) + f"; while sure at most {e[s].max():.2f} m off")


def reloc(folder, files):
    """Own place in a known map: reloc <folder of the map drive> <folder of the other drive> <file> [<folder> <file> ...]. Right: within 0.5 m and 5 deg of the truth, measured against the old
    keyframe it was found on. Possible: an old keyframe within 5 m."""
    f = truth(folder)
    for d, n in zip(files[::2], files[1::2]):
        z, g = np.load(n), truth(d)
        for stage in [s for s in ("first", "until") if s in z.files]:      # as it is used: metres and seconds until it is sure (first: provisionally); the pose measured against the nearest old keyframe
            a, G = z[stage], f(z["map_t"])
            q, P = g(z["odo_t"][a[:, 4].astype(int)]), a[:, 5:].reshape(-1, 4, 4)
            t = np.array([np.argmin(np.linalg.norm(G[:, :3, 3] - x[:3, 3], axis=1)) for x in q])
            e = inv(inv(G[t]) @ q) @ inv(z["map_T"][t]) @ P
            off, w, s = np.linalg.norm(e[:, :3, 3], axis=1), ang(e[:, :3, :3]), a[:, 2] >= 0
            can = np.array([np.linalg.norm(G[:, :3, 3] - x[:3, 3], axis=1).min() < 5 for x in g(a[:, 0])])
            r = s & (off < 0.5) & (w < 5)
            v = lambda x: "%.0f / %.0f / %.0f" % (*np.percentile(x, [50, 90]), x.max()) if len(x) else "-"  # noqa: E731
            print(f"{os.path.basename(n):30s} {'provisional: ' if stage == 'first' else ''}put down {len(a)} times, {int(can.sum())} on known ground: sure and right {int(r.sum())}, SURE AND WRONG {int((s & ~r).sum())}, never sure {int((~s).sum())} ({int((~s & can).sum())} of them on known ground); "
                  f"until sure, median / 90 % / most: {v(a[r, 2])} m, {v(a[r, 3])} s; off {100 * np.median(off[r]) if r.any() else 0:.0f} cm median, {100 * off[r].max() if r.any() else 0:.0f} at most"
                  + "".join(f"\n      wrong: put down at {x[1]:.0f} m, sure after {x[2]:.0f} m, off {y:.2f} m, {v_:.1f} deg" for x, y, v_ in zip(a[s & ~r], off[s & ~r], w[s & ~r])))
        if "until" in z.files:
            continue
        a, G = z["tries"], f(z["map_t"])
        q, P = g(a[:, 0]), a[:, 9:].reshape(-1, 4, 4)
        t = a[:, 2].astype(int)
        e = inv(inv(G[t]) @ q) @ inv(z["map_T"][t]) @ P
        off, w = np.linalg.norm(e[:, :3, 3], axis=1), ang(e[:, :3, :3])
        right, sure = (t >= 0) & (off < 0.5) & (w < 5), a[:, 7] > 0
        can = np.array([(np.linalg.norm(G[:, :3, 3] - x[:3, 3], axis=1) < 5).any() for x in q])
        m = right & sure
        print(f"{os.path.basename(n):30s} {len(a)} tries, {int(can.sum())} on known ground: sure and right {int(m.sum())}, SURE AND WRONG {int((sure & ~right).sum())}, not sure {int((~sure).sum())} "
              f"(its best guess was right in {int((~sure & right).sum())}); off {100 * np.median(off[m]) if m.any() else 0:.0f} cm median, {100 * off[m].max() if m.any() else 0:.0f} cm at most")


def walls(folder, files):
    """Double walls: walls <folder> <keyframes.npz> <out of slam.py> ... The map is drawn with the poses as estimated and with the true poses, from the same scans. For every closed cell of the
    first: how far to the next closed cell of the second. A wall drawn twice has cells far from any true one. Before (odometry alone) and after the loops."""
    from scipy.ndimage import distance_transform_edt as edt
    import time
    from mapper import Mapper, cells
    f, z = truth(folder), np.load(files[0])
    m, x, t = np.r_[0, np.cumsum(z["kf_n"])], z["kf_x"], z["t"][z["kf"]]
    G = f(t)

    def draw(odo, T):
        M = Mapper(loops=False)
        for k, A in enumerate(odo):
            y = x[m[k]:m[k + 1]].astype(float) @ A[:3, :3].T
            M.keyframe(A, None, t[k])
            c = cells(y)
            M.learn(c[:, 0] + A[0, 3], c[:, 1] + A[1, 3], np.ones(len(c), bool), c[:, 2] > 0, None, None, t[k])
        M.flush()
        M.S.G.T = list(T)
        a = time.perf_counter()
        return M.prior(), time.perf_counter() - a, len(M.tiles)
    P, _, _ = draw(G, G)
    D = edt(~P["occ"]) * P["cell"]
    for n in files[1:]:
        r = np.load(n)
        if len(r["odo"]) != len(G):
            continue
        for name, T in (("before", r["odo"]), ("after", r["T"])):
            u, v = T[:, :2, 3] - T[:, :2, 3].mean(0), G[:, :2, 3] - G[:, :2, 3].mean(0)            # the whole way laid on the true one as well as possible: where the map lies is not the question
            a = np.arctan2((u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]).sum(), (u * v).sum())
            A = np.array([[np.cos(a), -np.sin(a), 0, 0], [np.sin(a), np.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
            A[:2, 3] = G[:, :2, 3].mean(0) - A[:2, :2] @ T[:, :2, 3].mean(0)
            Q, ms, tiles = draw(r["odo"], T)
            i, j = np.nonzero(Q["occ"])
            c, s = A[0, 0], A[1, 0]
            u, v = Q["origin"][0] + (j + 0.5) * Q["cell"], Q["origin"][1] + (i + 0.5) * Q["cell"]
            u, v = c * u - s * v + A[0, 3], s * u + c * v + A[1, 3]
            a, b = np.floor((v - P["origin"][1]) / P["cell"]).astype(int).clip(0, D.shape[0] - 1), np.floor((u - P["origin"][0]) / P["cell"]).astype(int).clip(0, D.shape[1] - 1)
            d = D[a, b]
            print(f"{os.path.basename(n):26s} {name:6s} {len(d)} closed cells, off a true wall by more than 0.2 / 0.3 / 0.5 m: {100 * (d > 0.2).mean():.1f} / {100 * (d > 0.3).mean():.1f} / {100 * (d > 0.5).mean():.1f} %;"
                  f" drawn in {ms:.2f} s from {tiles} tiles")


def decoys(folder, files):
    """The hard case for false loops: every piece of a drive (keyframes from odom.py kf=...) is looked for everywhere, but ONLY on pieces that truly lie more than 20 m away. The right place is not among
    them, so every loop taken is a false one. `agree`: two of them that tell the same story, which is what slam.py demands."""
    import loops as L
    import slam
    f = truth(folder)
    for n in files:
        z = np.load(n)
        m, x, T, t = np.r_[0, np.cumsum(z["kf_n"])], z["kf_x"], z["T"][z["kf"]], z["t"][z["kf"]]
        way = np.r_[0, np.cumsum(np.linalg.norm(np.diff(T[:, :3, 3], axis=0), axis=1))]
        P, G = L.pieces(T, [x[a:b] for a, b in zip(m, m[1:])], way, step=10.0), f(t)
        g, taken, best = slam.Graph(), [], []
        g.odo, tries = T, 0
        for q in P:
            old = [p for p in P if np.linalg.norm(G[p.key][:3, 3] - G[q.key][:3, 3]) > 20 and abs(p.at - q.at) > slam.OLD]
            a = slam.look(q, old, lambda p: L.flat(T[p.key]), lambda p: None) if old else None
            q.rot, q.hrot = {}, None
            tries += bool(old)
            if a is not None:
                best.append((a["s"], a["share"], a["against"], a["lead"]))
                taken += [a] if a["ok"] else []
        c = sum(slam.same_story(a, b, g) for i, a in enumerate(taken) for b in taken[:i])
        k = np.array(sorted(best, key=lambda b: -b[0] * b[1])[:3]).round(2).tolist()
        print(f"{os.path.basename(n):30s} {tries} pieces looked for where they are not: passed the single test {len(taken)}, pairs that agree {c}; nearest to passing (score, share, against, lead) {k}")


def start(folder, files):
    """Tilt against gravity over the first minute after switching on, and what was found of the offset of the accelerometer."""
    import json
    f, b = truth(folder), json.load(open(os.path.join(folder, "meta.json")))["true_imu_offsets"]["acc"]
    for n in files:
        z = np.load(n)
        t, G = z["t"] - z["t"][0], f(z["t"])
        a = np.degrees(np.arccos((z["up"] * G[:, 2, :3]).sum(1).clip(-1, 1)))
        print(f"{os.path.basename(n):26s} tilt (deg), mean of 1 s, at " + ", ".join(f"{x} s {a[(t > x - 0.5) & (t < x + 0.5)].mean():.2f}" for x in (2, 5, 8, 12, 20, 30, 45, 58) if x < t[-1])
              + f"; largest from 20 s on {a[t > 20].max():.2f}, above 0.3 / 0.5 deg in {100 * (a[t > 20] > 0.3).mean():.0f} / {100 * (a[t > 20] > 0.5).mean():.1f} % of the time; offset found {z['ba'].round(3)}, true {np.round(b, 3)}")


if __name__ == "__main__":
    dict(start=start, odom=odom, model=model, table=table, loops=loops, reloc=reloc, decoys=decoys, walls=walls, slips=slips, calm=calm, events=events, holds=holds)[sys.argv[1]](sys.argv[2], sys.argv[3:])
