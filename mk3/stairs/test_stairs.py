"""test_stairs.py [n=12] [seed=5000] [up] [down] [130x320] [150x300] [cargo|empty] [quiet] : random whole flights in the full model, one line per run, then a table.
Uses sim/model.py's Robot (actuator limits, one-way clutches, depth) step by step and stairs.py as the robot would, not the compiled loop of the optimiser.
Randomised: friction 0.6-0.9, mass +-5 %, centre of mass 16-32 mm below the axle (24 +- 8, arms stowed) and +-8 mm along x, 4 kg cargo in every third run
(centre of mass 13 mm lower), start +-0.1 m along and across, heading +-5 deg, every edge and tread +-5 mm. What the controller gets wrong: every edge +-10 mm,
rise as drawn, height +-5 mm, pitch and lean +-1 deg, speed +-3 % and 0.03 m/s of noise, torques 4 or 6 ms late (2 or 3 steps, 5 ms on average)."""
import sys, os, math, time
from concurrent.futures import ProcessPoolExecutor
from collections import deque
import numpy as np


def run(a):
    from roll import Flight, Down, M, mujoco, FG, BG, C, tipmass
    from stairs import StairClimber
    rise, tread, up, seed, cargo, params = a
    rng = np.random.default_rng(seed)
    f = (Flight if up else Down)(rise, tread, jitter=0.005, seed=seed); f.sample(rng, 1.0, cargo)
    r, m, d, p, nb = f.r, f.m, f.d, f.par, f.nb
    c = StairClimber(f.Xk[1:], f.H, up, params=params)
    noise = np.random.default_rng(seed + 1); r.load, r.sink = [0., 0.], 0.
    m.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_ENERGY); mujoco.mj_forward(m, d)
    q4 = deque([np.zeros(4)] * int(nb[4])); dt = m.opt.timestep; al = dt * 2 * math.pi * 15; al /= 1 + al
    sq, peak, pen, lp, raw = np.zeros(4), np.zeros(4), np.zeros(3), np.zeros((2, 3)), np.zeros((2, 3)); tw = np.zeros(4); mw = np.zeros(2)
    mx = dict(lean=0., pit=-9., pmin=9., v=0., tyre=0., tip=0., body=0., tipw=0., wheel=0., wheel_raw=0., F=np.zeros((2, 3)), R=np.zeros(2), raw=np.zeros(2), rawside=np.zeros(2))
    bal = lo = gain = 0.; e0 = None; ts = [0.]; i0 = 1; why = "out of time"; k = tc = 0
    air, tdt, dv, tp = np.ones(4), np.full(4, -9.), np.zeros(4), np.zeros((2, 3, 2)); mx.update(ex=-9., vland=0.)
    FA = [(d.sensor("f_" + n).data) for n in FG]; DA = [(d.sensor("d_" + n).data) for n in FG + BG]; J4 = ("wheelL", "wheelR", "armF", "armR")
    while k < 70 * 500:
        q = r.state()
        g = dict(q); g["pos"] = q["pos"] + [0, 0, nb[5]]; g["swing"], g["pitch"] = q["swing"] - nb[0], q["pitch"] - nb[0]; g["roll"] = q["roll"] + nb[1]
        g["v"] = q["v"] * (1 + nb[2]) + noise.normal() * nb[3]; g["vz"] = q["vz"] + noise.normal() * nb[3]
        t0 = time.perf_counter(); q4.append(c.step(g)); tc += time.perf_counter() - t0
        r.apply(q4.popleft()); w0 = np.array([r.qd(n) for n in J4]); r.step(); k += 1
        w1 = np.array([r.qd(n) for n in J4]); e = float(d.energy.sum())
        if e0 is not None: bal += e - e0 - work; lo = min(lo, bal); gain = max(gain, bal - lo)
        e0 = e; work = float((r.tau * (w0 + w1) / 2).sum()) * dt
        pen = np.maximum(pen, r.depth()); sq += r.tau ** 2; peak = np.maximum(peak, abs(r.tau))
        dd = [-float(x[0]) for x in DA]; mx["tyre"] = max(mx["tyre"], *dd[:2]) if k * dt > .3 else 0.; mx["tip"] = max(mx["tip"], *dd[2:6]); mx["body"] = max(mx["body"], *dd[6:])
        cy, sy = math.cos(q["yaw"]), math.sin(q["yaw"]); ph = -q["swing"]
        for j in range(2):
            A = 2.6947 - (q["qF"] if j == 0 else q["qR"]) + (ph if j == 0 else -ph); s = 1 if j == 0 else -1
            F = -(FA[2 + 2 * j] + FA[3 + 2 * j]); h = F[0] * cy + F[1] * sy
            v = np.array([s * h * math.cos(A) + F[2] * math.sin(A), -s * h * math.sin(A) + F[2] * math.cos(A), -F[0] * sy + F[1] * cy])
            lp[j] += al * (v - lp[j]); mx["F"][j] = np.maximum(mx["F"][j], abs(lp[j])); mx["R"][j] = max(mx["R"][j], np.linalg.norm(lp[j])); mx["raw"][j] = max(mx["raw"][j], np.linalg.norm(v)); mx["rawside"][j] = max(mx["rawside"][j], abs(v[2]))
            for h in range(2): tw[2 * j + h] += al * (np.linalg.norm(FA[2 + 2 * j + h]) - tw[2 * j + h])
            # overlap of a tip wheel beyond a real one (86A): d_F = 1.7 mm (F/383 N)^(2/3), x 1.3 on an edge; for 50 ms after a touch-down (d_F^2.5 + d_v^2.5)^.4, d_v = .92 mm (m/.45 kg)^.4 (v/.5 m/s)^.8
            pp, a2 = d.qpos, [2.6947 - r.q("armF") - float(r.state()["swing"]), 2.6947 - r.q("armR") + float(r.state()["swing"])]; p2 = -float(r.state()["swing"])
            xp = pp[0] * cy + pp[1] * sy; tx = xp + s * (C.PX * math.cos(p2) + C.L * math.cos(a2[j])); tz = pp[2] + s * C.PX * math.sin(p2) + C.L * math.sin(a2[j]); wx = pp[0] + (tx - xp) * cy
            tp[j, 2], tp[j, 1], tp[j, 0] = tp[j, 1].copy(), tp[j, 0].copy(), (tx, tz); nose, nx, nz, best = 1., 0., 1., 1e9
            for ii in range(1, f.n + 1):
                px, pz = (f.Xr[ii] + C.RN - wx, tz - f.Hr[ii] + C.RN) if up else (wx - f.Xr[ii] + C.RN, tz - f.Hr[ii - 1] + C.RN); gg = math.hypot(max(px, 0.), max(pz, 0.))
                if px > 0 and gg < .06 and gg < best: best, nx, nz, nose = gg, (-1. if up else 1.) * px / gg, max(pz, 0.) / gg, 1.3 if pz > 0 else 1.
            for h in range(2):
                q_ = 2 * j + h; dp = max(dd[2 + q_], 0.)
                if dp <= 0: air[q_] += dt; continue
                if air[q_] > 0. and k * dt > .3:
                    vn = max(-((tp[j, 1] - tp[j, 2]) @ (nx, nz)) / dt, 0.); tdt[q_] = k * dt; mx["vland"] = max(mx["vland"], vn)
                    dv[q_] = .92e-3 * (.5 * tipmass(p2, a2[0], a2[1], j, nx, nz, r.mass) / .45) ** .4 * (vn / .5) ** .8
                air[q_] = 0.; dF_ = .0017 * nose * (np.linalg.norm(FA[2 + q_]) / 383.) ** (2 / 3)
                if k * dt > .3: mx["ex"] = max(mx["ex"], dp - ((dF_ ** 2.5 + dv[q_] ** 2.5) ** .4 if k * dt - tdt[q_] < .05 else dF_))
            W = np.linalg.norm(FA[j]); mw[j] += al * (W - mw[j]); mx["wheel_raw"] = max(mx["wheel_raw"], W)
        mx["tipw"] = max(mx["tipw"], tw.max()); mx["wheel"] = max(mx["wheel"], mw.max())
        mx["lean"] = max(mx["lean"], abs(q["lean"])); mx["pit"] = max(mx["pit"], ph); mx["pmin"] = min(mx["pmin"], ph); mx["v"] = max(mx["v"], abs(q["v"]))
        if c.i != i0: ts.append(k * dt); i0 = c.i
        if c.done and q["pos"][0] > f.X[-1] + .9: why = ""; break
        if abs(q["lean"]) > .6: why = "FELL SIDEWAYS"; break
        if abs(ph) > 1.6: why = "TURNED OVER"; break
        if k * dt - ts[-1] > 20.: why = "gave up, standing" if c.gave_up else "stuck, standing"; break
    v = dict(edges=c.i - 1, t=ts[-1] / max(c.i - 1, 1), rep=c.repeats, lean=math.degrees(mx["lean"]), pit=math.degrees(mx["pit"]), pmin=math.degrees(mx["pmin"]), vmax=mx["v"], rms=np.sqrt(sq / k), peak=peak,
             tyre=mx["tyre"] * 1e3, over=pen[0] * 1e3, tip=mx["tip"] * 1e3, body=mx["body"] * 1e3, F=mx["F"], R=mx["R"], raw=mx["raw"], rawside=mx["rawside"], tipw=mx["tipw"], wheel=mx["wheel"], wheel_raw=mx["wheel_raw"], gain=gain, cargo=p["cargo"], ex=mx["ex"] * 1e3, vland=mx["vland"])
    v["bad"] = [n for n, b in (("tyre", v["tyre"] > 8.), ("tip overlap", v["ex"] > 0.), ("landing", v["vland"] > .3), ("body", v["body"] > 0.), ("tip force", max(v["R"]) > 515.), ("side", v["F"][:, 2].max() > 80.), ("tip wheel", v["tipw"] > 383.), ("wheel", v["wheel"] > 1148.)) if b]
    line = "%dx%d %-4s %d %-5s %s | %d of 6, %.1f s, %.2f s each, repeats %d | lean %.1f pitch %.0f..%.0f v %.2f | rms %s peak %.0f | tyre %.1f tip %.2f body %.2f mm | tip N F %.0f R %.0f (raw %.0f %.0f) side %.0f %.0f one wheel %.0f, main wheel %.0f (raw %.0f) | gain %.1f J | mu %.2f m %.1f zc %.0f xc %.0f | %.0f us" % (
        rise * 1e3 + .5, tread * 1e3 + .5, "up" if up else "down", seed, "cargo" if p["cargo"] else "", "OK  " if not why else "FAIL " + why, c.i - 1, k * dt, v["t"], v["rep"], v["lean"], v["pmin"], v["pit"], v["vmax"], v["rms"].round().astype(int), peak.max(), v["tyre"], v["tip"], v["body"],
        *mx["R"], *mx["raw"], mx["F"][0, 2], mx["F"][1, 2], mx["tipw"], mx["wheel"], mx["wheel_raw"], gain, p["mu"], p["mass"], p["zc"] * 1e3, p["xc"] * 1e3, tc / k * 1e6)
    line += " | beyond the tip's rule %+.2f mm, landing %.2f m/s | %s" % (v["ex"], v["vland"], "VALID" if not v["bad"] and not why else "over: " + ", ".join(v["bad"]))
    return (rise, tread, up), not why, line, v


if __name__ == "__main__":
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    A = sys.argv[1:]; num = [int(a) for a in A if a.isdigit()]; n = num[0] if num else 12; s0 = num[1] if len(num) > 1 else 5000
    G = [(.13, .32)] * ("130x320" in A or "150x300" not in A) + [(.15, .30)] * ("150x300" in A or "130x320" not in A); D = [True] * ("up" in A or "down" not in A) + [False] * ("down" in A or "up" not in A)
    npy = [np.load(a) for a in A if a.endswith(".npy")]; cg = True if "cargo" in A else False if "empty" in A else None
    jobs = [(*g, d, s0 + i, cg, npy[0] if npy else None) for g in G for d in D for i in range(n)]; res = {}
    with ProcessPoolExecutor(int(os.environ.get("NP", "2"))) as ex:
        for key, ok, line, v in ex.map(run, jobs):
            if "quiet" not in A: print(line, flush=True)
            res.setdefault(key, []).append((ok, v))
    for (r, t, up), l in res.items():
        print("\n%.0f x %.0f %s: %d of %d" % (r * 1e3, t * 1e3, "up" if up else "down", sum(a for a, _ in l), len(l)) + " reached the end, %d of them inside every limit; over: %s" % (sum(a and not v["bad"] for a, v in l), {b: sum(b in v["bad"] for a, v in l if a) for a, w in l if a for b in w["bad"]}))
        for name, V in (("empty", [v for _, v in l if not v["cargo"]]), ("4 kg cargo", [v for _, v in l if v["cargo"]])):
            if not V: continue
            M_ = lambda k: np.max([v[k] for v in V], 0)
            print("  %-10s n %d: %.2f s per edge, repeats %d, lean max %.1f, pitch %.0f..%.0f deg, v max %.2f, torque rms worst %s peak %.0f N m, tyre pressed %.1f (beyond its load curve %.1f) tip %.2f body %.2f mm, energy gain %.1f J" % (
                name, len(V), np.mean([v["t"] for v in V]), sum(v["rep"] for v in V), M_("lean"), min(v["pmin"] for v in V), M_("pit"), M_("vmax"), M_("rms").round().astype(int), M_("peak").max(), M_("tyre"), M_("over"), M_("tip"), M_("body"), M_("gain")))
            F = M_("F"); R = M_("R"); w = M_("raw"); ws = M_("rawside")
            print("  %-10s tip forces (15 Hz) front: along %.0f across %.0f sideways %.0f total %.0f, raw %.0f / side %.0f; rear: along %.0f across %.0f sideways %.0f total %.0f, raw %.0f / side %.0f; one tip wheel %.0f; main wheel %.0f, raw %.0f N" % (
                "", *F[0], R[0], w[0], ws[0], *F[1], R[1], w[1], ws[1], M_("tipw"), M_("wheel"), M_("wheel_raw")))
