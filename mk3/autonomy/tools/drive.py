"""Scripted drive for LiDAR recordings: the robot in full physics, with people, on the daily round's way (stairs left out), the same places passed three
times, once in the opposite direction. No sensors and no autonomy: the way comes from the map, the pose from the simulation. Written is only what
moves; scans.py casts the rays afterwards.
    drive.py <file.npz> [until s] [seed] [walking speed m/s]
In the file: t, q (robot joints, 500 Hz), qd (velocity of the axle's middle, world; turn rates, body), tt, people (50 Hz), things (loose bodies, 50 Hz)."""
import math, os, re, sys, time
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import mujoco, numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter1d
import play, quarterworld as Q
from planner import Caps
OUT, UNTIL = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 1e9
SEED, V = int(sys.argv[3]) if len(sys.argv) > 3 else 0, float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
STILL = float(os.environ.get("STILL", 0))                          # s it stands before it starts
LAP = ["home", "passage_west", "crossing_east", "crossing_west", "bakery", "crossing_west", "crossing_east", "bookshop", "cafe", "library_desk", "back_door", "bridge",
       "hill", "culvert", "market", "lane_west", "passage_west", "home"]
STOPS = LAP + LAP[-2::-1] + LAP[1:9]


def smooth(p, ds=0.05, sig=0.3):
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    k = np.r_[True, np.diff(s) > 1e-6]
    u = np.arange(0, s[-1], ds)
    q = np.stack([np.interp(u, s[k], p[k, i]) for i in (0, 1)], 1)
    return gaussian_filter1d(q, sig / ds, axis=0, mode="nearest")


def square(w, p, room=0.9):
    """Kerbs on the way are crossed along their normal: the way before and after them is put on that line. Returns the way and where kerbs lie on it."""
    z = w.ground(p[:, 0], p[:, 1])
    step = np.r_[0, np.abs(np.diff(z))]                             # over 5 cm: a kerb, not a slope
    on, out, at, i = np.flatnonzero(step > 0.018), [], [], 0
    M, cell = w.prior, w.prior["cell"]
    room_at = distance_transform_edt(~M["occ"]) * cell
    free = lambda q: room_at[((q[:, 1] - M["origin"][1]) / cell).astype(int), ((q[:, 0] - M["origin"][0]) / cell).astype(int)].min()  # noqa: E731
    groups = np.split(on, np.flatnonzero(np.diff(on) > 1.6 / 0.05) + 1) if len(on) else []
    for g in groups:
        a, b = g[0], g[-1]
        c = p[a]
        x, y = np.meshgrid(np.arange(-0.4, 0.41, 0.04), np.arange(-0.4, 0.41, 0.04))
        gy, gx = np.gradient(w.ground(c[0] + x, c[1] + y))
        big = np.hypot(gx, gy) > 0.008
        th = 0.5 * math.atan2(2 * (gx * gy)[big].sum(), (gx * gx - gy * gy)[big].sum())
        n = np.array([math.cos(th), math.sin(th)])
        d = p[min(b + 10, len(p) - 1)] - p[max(a - 10, 0)]
        n = n if n @ d > 0 else -n
        L = np.linalg.norm(p[b] - c)
        for k in (1.0, 0.7, 0.45, 0.0):                             # only where there is room for it: 0.32 m the robot, 0.13 m to spare
            lo, hi = max(a - int((room + 0.7) * k / 0.05), i), min(b + int((room + 0.7) * k / 0.05), len(p))
            line = np.array([c - room * k * n, c, c + (L + room * k) * n])
            whole = np.concatenate([p[lo:lo + 1], line, p[hi - 1:hi]])
            if k == 0 or free(np.concatenate([u + (v - u) * np.linspace(0, 1, 30)[:, None] for u, v in zip(whole, whole[1:])])) > 0.45:
                break
        out += [p[i:lo], line] if k else [p[i:hi]]
        at.append((c, L))
        i = hi
    return np.concatenate(out + [p[i:]]), at


def main():
    P = play.Play("daily_round", True, SEED, verbose=False)
    sim, w, pl = P.sim, P.w, P.places
    Q.MOVED = re.compile("(?!)")                                  # the way is laid round everything that stands there, on the robot's map or not
    w.prior = w._survey([g for g in w.G if g["name"] not in w.ground_names and g["name"] != "door_leaf"])       # (it stands open)
    legs = [np.array([pl[LAP[0]][:2]])]
    for a, b in zip(STOPS, STOPS[1:]):
        legs.append(np.array(P.way(pl[a][:2], pl[b][:2])))
    p, kerbs = square(w, smooth(np.concatenate(legs)))
    p = smooth(p, sig=0.12)
    length = 0.05 * len(p)
    sim.est_state, sim.height = lambda: sim.s, w.ground
    m, d = sim.r.m, sim.r.d
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE and m.jnt_qposadr[j] > 0]
    nq = min([m.jnt_qposadr[j] for j in free], default=m.nq)          # the robot's joints come first
    T, QP, QD, TT, PE, TH = [], [], [], [], [], []
    after = sim._after

    def rec(s0):
        after(s0)
        T.append(sim.t), QP.append(d.qpos[:nq].copy()), QD.append(d.qvel[:6].copy())
        if sim.k % 10 == 0:
            TT.append(sim.t), PE.append(d.mocap_pos.astype(np.float32)), TH.append(d.qpos[nq:].astype(np.float32))
    sim._after = rec
    i, wall, told, best, back, tries, waited, turning = 0, time.time(), 0, (0, 0.0), 0.0, 0, 0.0, False
    while sim.t < UNTIL and i < len(p) - 8:
        s, me = sim.s, sim.plane_xy()
        j = np.arange(i, min(i + 40, len(p)))
        i = int(j[np.argmin(np.hypot(*(p[j] - me).T))])
        near = min((np.linalg.norm(me - c) - L for c, L in kerbs), default=9.0)
        q = p[min(i + (8 if near < 1.2 else 12), len(p) - 1)] - me
        e = math.remainder(math.atan2(q[1], q[0]) - s["yaw"], 2 * math.pi)
        v, om = min(V, 0.35 + max(near - 0.7, 0.0)), 2.2 * e
        turning = abs(e) > (0.25 if turning else 0.9) and near > 0.6
        if turning:
            v, om = 0.0, math.copysign(1.2, e)
        else:
            v *= max(math.cos(e), 0.2) / (1 + 0.8 * abs(e))
        u = np.array([math.cos(s["yaw"]), math.sin(s["yaw"])])
        for o in P.stage.actors.dyn:                                  # somebody right ahead: wait
            r = o["p"] - me
            if o["here"] and o["z"] > 0.3 and 0 < r @ u < 0.7 + 0.8 * max(s["v"], 0.5) and abs(r @ [-u[1], u[0]]) < 0.65:
                v, waited = 0.0, waited + 0.02
        if i > best[0] + 4 or sim.ll.mode in ("getup", "unfold", "ball"):
            best, tries = (i, sim.t), tries if i <= best[0] + 4 else 0
        elif sim.t - best[1] > 12.0:                                  # does not get on: half a metre back, and once more
            back, best, tries = sim.t + 1.5, (best[0], sim.t), tries + 1
            print(f"   stuck at {me.round(2)} mode {sim.ll.mode} {sim.ll.blocked} {sim.touches[-1:]}", flush=True)
            if tries > 4:
                break
        if sim.t < back:
            v, om = -0.35, 0.0
        if sim.t < STILL:
            v, om = 0.0, 0.0
        lo, hi, wm = sim.ll.limits()
        v, om = float(np.clip(v, lo, hi)), float(np.clip(om, -max(wm, 0.2), max(wm, 0.2)))
        sim.advance(v, om, 0.02, hold=v == 0 and om == 0, request="unfold" if sim.ll.mode == "ball" else None)
        if sim.t > told:
            told += 20
            print(f"{sim.t:6.1f} s  {0.05 * i:6.1f} of {length:.0f} m  {me.round(1)}  {sim.ll.mode} v {s['v']:.2f}  falls {sim.falls} touches {len(sim.touches)} wall {time.time() - wall:.0f}", flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(OUT)), exist_ok=True)
    world = Q.fingerprint(w.G, w.q)
    np.savez_compressed(OUT, t=T, q=QP, qd=np.array(QD, np.float32), tt=TT, people=PE, things=TH, seed=SEED, world=world, way=p.astype(np.float32), v=V)
    print(f"{'whole way' if i >= len(p) - 8 else 'ENDED EARLY'}: {sim.t:.0f} s, {sim.path_len:.0f} m, falls {sim.falls}, leans {sim.leans}, waited {waited:.0f} s, touches {sim.touches}, {os.path.getsize(OUT) / 1e6:.0f} MB, wall {time.time() - wall:.0f} s")


if __name__ == "__main__":
    main()
