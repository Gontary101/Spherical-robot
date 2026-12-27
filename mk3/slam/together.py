"""Both sides of MAP.md at work at once: autonomy's Play drives a mission of the quarter, this mapper gives it the only map it has.
    together.py <mission> <out.npz> [--full] [--filter] [--leg place,place,...] [--until s] [--seed n] [--rounds n]
What the robot gets beforehand: where it starts, where the places are, and the rules that people have drawn (roads, stairs, closed). No wall, no kerb, no tree.
--wrong    way,shift,back: a false loop put in by hand: at so many metres of way the map says for the next `back` metres, and says it is sure, that the robot stands `shift` m further on than it does
--full     the robot in full physics (else autonomy's kinematic stand-in)
--shared   one timed LiDAR acquisition, with --full --filter. Reported separately from the historical two-scan experiment.
--mount-deg x,y,z   rotation vector sensor-to-body in degrees in the simulator, with --shared
--bend s,x,y,z      additional rotation at time s. The filter is not informed of the change.
--watch-mast        withhold navigation and latch lost on a large tilt innovation. Experimental.
--edge-watch R      also check persistent common height at R metres with --watch-mast
--raw-navigation    suppress the mounting correction only in the local planner, still de-skew each ray
--filter   its pose comes from lio.py on 200 000 rays a second, IMU and wheels (needs --full); else from simworld.Odometry, which has the errors measured in the README, and the keyframes are its thin scans
The truth is read for the figures at the end only: how far the place on the map is off, loops wrong by more than 0.5 m or 5 deg, how much of the map is right, and whether a corrected map jolts the drive.
AUT, GYRA_MK3_SNAPSHOT: other folders of autonomy/ and of control/ + sim/ (a frozen state)."""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
AUT = os.environ.get("AUT", os.path.join(HERE, "..", "autonomy"))
sys.path[:0] = [AUT, os.path.join(AUT, "tools")]
import mujoco  # noqa: E402
import play  # noqa: E402
import scans as S  # noqa: E402
import simworld  # noqa: E402
sys.path.append(HERE)
import loops as L  # noqa: E402
from lio import LIO, exp3, log3  # noqa: E402
from timed_sweep import MastWatch, ray_frame, sample_mask  # noqa: E402
from mapper import Mapper, Mounting  # noqa: E402
from slam import heading  # noqa: E402

S.W["pattern"] = None                                             # scans.rays: its even pattern
KF, EVERY, STAND = 0.4, 3.0, 2.5                                   # m between keyframes; s between two maps when nothing has moved; s it stands after switching on (--filter)


def pose(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


class Senses:
    """The raw data of the last 0.1 s, made as scans.py makes them from a recording (no glass, no mixed points), and the filter that reads them."""

    def __init__(self, sim, seed, *, shared=False, mount=None, bend=None):
        self.shared, self.bend = shared, bend
        self.physical_mount = exp3(np.radians(np.zeros(3) if mount is None else mount))
        if shared:
            for a, n in ((mount, 3), (bend, 4)):
                if a is not None and (np.shape(a) != (n,) or not np.isfinite(a).all()):
                    raise ValueError('bad rotation or time')
            if bend is not None and bend[0] < 0:
                raise ValueError('negative change time')
        self.view, self.returns, self.stats = None, None, []
        self.ready_mast = True
        self.sim, self.m, self.k = sim, sim.r.m.__copy__(), 0
        self.m.geom_margin[:] = 0
        self.d, self.rows, self.scene = mujoco.MjData(self.m), [], []
        self.r = np.random.default_rng((seed, 5))
        self.bias = np.r_[self.r.uniform(-1, 1, 3) * math.radians(1.0), self.r.uniform(-1, 1, 3) * 0.020 * 9.81]
        self.imu, self.wheels, self.cum, self.v0 = [], [], np.zeros(6), None
        self.f = LIO(pose(S.IMU_AT, np.eye(3)), pose([0, 0, simworld.LIDAR_Z], np.diag([1.0, -1.0, -1.0])))
        self.ms, after = [], sim._after

        def rec(s0):
            after(s0)
            self.tick()
        sim._after = rec
        self.tick()

    def tick(self):
        """500 Hz: turn rate and specific force summed up, every 5 ms (its mean) one value of the IMU; wheels at 100 Hz, in steps of 1/4096 of a turn."""
        sim, d = self.sim, self.sim.r.d
        b, t = sim.r.bid["base"], sim.t
        R, w = d.xmat[b].reshape(3, 3).copy(), d.qvel[3:6].copy()
        v = d.qvel[:3] + R @ np.cross(w, S.IMU_AT)
        if self.v0 is not None:
            was, h = self.cum.copy(), t - self.t
            self.cum += h * np.r_[w, R.T @ ((v - self.v0) / h + [0, 0, 9.81])]
            n = math.floor(t * S.IMU_HZ + 1e-6)
            if n > math.floor(self.t * S.IMU_HZ + 1e-6):
                e = n / S.IMU_HZ
                c = was + (self.cum - was) * (e - self.t) / h
                self.bias += self.r.normal(0, np.repeat([math.radians(0.002), 3e-5 * 9.81], 3) / math.sqrt(S.IMU_HZ))
                y = (c - self.last) * S.IMU_HZ + self.bias + self.r.normal(0, np.repeat([math.radians(0.014), 175e-6 * 9.81], 3) * math.sqrt(S.IMU_HZ / 2))
                self.imu.append(np.r_[e, y])
                self.last = c
        else:
            self.last = np.zeros(6)
        self.t, self.v0 = t, v.copy()
        self.rows.append(np.r_[t, d.qpos[:7]])
        if self.shared:
            self.ready_mast &= abs(sim.mast - simworld.S.MAST_TRAVEL * .001) <= .003
        if sim.k % 5 == 0:
            self.wheels.append(np.r_[t, np.floor(d.qpos[7:9] / (2 * math.pi / 4096)) * 2 * math.pi / 4096])
            self.scene.append((t, d.qpos.copy(), d.mocap_pos.copy()))

    def scan(self):
        """The 0.1 s that have just ended: points in the body frame, each at its own time."""
        t, az, el = S.rays(self.k)
        if self.shared:
            if abs(self.rows[0][0] - t[0]) > 1e-8 or abs(self.sim.t - (t[0] + S.FRAME)) > 1e-8:
                raise ValueError('out-of-order LiDAR and simulation clocks')
            faults = self.sim.w.faults
            if faults.get('mirror') or faults.get('lidar_spurious', 0.) > 0:
                raise ValueError('the timed scanner does not model reflected or spurious rays')
        n, z = len(t), np.array(self.rows)
        D = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
        E = D + math.radians(0.15) * self.r.normal(size=D.shape)
        E = E / np.linalg.norm(E, axis=1, keepdims=True) * [1.0, -1.0, -1.0]
        if self.shared:
            # Perturb the actual rays in the simulator. The reported ray
            # directions remain nominal. No angle truth reaches the filter.
            E = E @ self.physical_mount.T
            if self.bend is not None:
                mask = t >= self.bend[0]
                E[mask] = E[mask] @ exp3(np.radians(self.bend[1:])).T
        dist, ok = np.zeros(n), np.zeros(n, bool)
        q = z[:, 4:8] * np.sign((z[:, 4:8] * z[0, 4:8]).sum(1))[:, None]
        for s in np.array_split(np.arange(n), S.SLICES):           # turned and shifted beam by beam, the scene stands for 5 ms
            u = t[s]
            p = np.stack([np.interp(u, z[:, 0], z[:, i]) for i in (1, 2, 3)], 1)
            interp = np.stack([np.interp(u, z[:, 0], q[:, i]) for i in range(4)], 1)
            if self.shared:
                R = ray_frame(interp)
            else:
                w, x, y, k = (interp / np.linalg.norm(q[0])).T
                R = np.stack([1 - 2 * (y * y + k * k), 2 * (x * y - w * k), 2 * (x * k + w * y), 2 * (x * y + w * k), 1 - 2 * (x * x + k * k), 2 * (y * k - w * x), 2 * (x * k - w * y), 2 * (y * k + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
            o, G = p + R[:, :, 2] * simworld.LIDAR_Z, np.einsum("nij,nj->ni", R, E[s])
            c = o[len(s) // 2]
            _, self.d.qpos[:], self.d.mocap_pos[:] = min(self.scene, key=lambda a: abs(a[0] - u[len(s) // 2]))
            mujoco.mj_kinematics(self.m, self.d)
            a, g = np.zeros(len(s)), np.zeros(len(s), np.int32)
            mujoco.mj_multiRay(self.m, self.d, c, np.ascontiguousarray(G).ravel(), np.array([1, 1, 0, 0, 0, 0], np.uint8), 1, -1, g, a, None, len(s), S.REACH)
            ok[s] = (g >= 0) & (a > 0) & (self.sim.kind[g] != 3)
            dist[s] = a - ((o - c) * G).sum(1)
        ok &= (dist > 0.1) & (self.r.random(n) > 0.02)
        if self.shared:
            if not self.ready_mast:
                ok[:] = False
            if faults.get('lidar_sector') is not None:
                middle, width = faults['lidar_sector']
                ok &= np.abs((-az - middle + np.pi) % (2*np.pi) - np.pi) >= width / 2
            self.view = sample_mask(n, self.sim.N_LIDAR)[ok]
        x = D[ok] * (dist[ok] + self.r.normal(0, 0.02, ok.sum()))[:, None] * [1.0, -1.0, -1.0] + [0, 0, simworld.LIDAR_Z]
        self.k += 1
        return x, t[ok]

    def __call__(self):
        """One step of the filter; before 0.1 s there is no scan."""
        if self.sim.t < 0.0999:
            return False
        x, s = self.scan()
        I, W = np.array(self.imu), np.array(self.wheels)
        a = time.perf_counter()
        self.f(x, s, I, W[-12:] if len(W) >= 10 else None, save_motion=self.shared)
        if self.shared:
            self.returns = (x, s)
            eye = self.f.at + self.f.l
            self.view &= np.linalg.norm(x - eye, axis=1) <= 25.
            self.ready_mast = abs(self.sim.mast - simworld.S.MAST_TRAVEL * .001) <= .003
        self.ms.append(1e3 * (time.perf_counter() - a))
        self.imu, self.rows, self.scene, self.wheels = [], self.rows[-1:], self.scene[-1:], self.wheels[-14:]
        return True

    def local_points(self, calibrated):
        if self.returns is None:
            return np.empty((0, 3))
        x, s = self.returns
        f = self.f
        result = f.sweep_motion.project(x[self.view], s[self.view], f.at, f.at + f.l,
                                        f.C if calibrated else np.eye(3))
        self.stats.append((f.t, len(x), len(result), int(calibrated), *np.degrees(log3(f.C))))
        return result


class Together:
    def __init__(self, P, filtered, seed, wrong=None, *, shared=False, mount=None, bend=None, raw_navigation=False, watch_mast=False, edge_watch=None):
        if shared and (not filtered or not P.full):
            raise ValueError('--shared requires --filter and --full')
        if not shared and (mount is not None or bend is not None or raw_navigation or watch_mast):
            raise ValueError('timed LiDAR settings require --shared')
        self.shared, self.raw_navigation = shared, raw_navigation
        if edge_watch is not None:
            from planner import Caps
            if not watch_mast or not 0.35 <= edge_watch <= 25.:
                raise ValueError('--edge-watch requires --watch-mast and a distance in [0.35, 25] m')
            self.monitor = MastWatch(distance=edge_watch, height=Caps.step_no/2.)
        else:
            self.monitor = MastWatch()
        self.watch_mast = watch_mast
        prior, sim = P.w.prior, P.sim
        self.P, self.sim, self.nav, self.see = P, sim, P.nav, sim.sense
        rules = {k: prior[k] for k in ("closed", "stairs", "roads", "cell", "origin") if k in prior}
        c, s = math.cos(sim.s["yaw"]), math.sin(sim.s["yaw"])
        start = pose([*sim.s["pos"]], np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]))
        self.M, self.S, self.mounting = Mapper(rules, start), Senses(sim, seed, shared=shared, mount=mount, bend=bend) if filtered else None, Mounting()
        empty = {k: np.zeros_like(prior[k]) if k == "occ" or k == "step" else prior[k] for k in prior}
        self.nav.prior, self.nav.learner = empty, self.M.learn     # the first tick draws with it
        self.last, self.sent, self.number, self.cuts, self.told = None, -9.0, -1, 0, None
        self.rows, self.true, self.maps, self.ms = [], [], [], []
        self.wrong, self.lies, self.told_by = wrong, [], []        # way, shift, back; when it began and ended; what the drive was doing, tick by tick
        sim.sense = self.sense

    def lie(self, t):
        """As a false loop does it: the pose jumps, the newest 10 m of ground come along, the 40 m before are stretched, everything older stays. No loop is looked for meanwhile, so that nothing takes it back early."""
        S, (a, d, b) = self.M.S, self.wrong
        way = np.array(S.way)
        if not self.lies and way[-1] >= a and self.M.sure is True:
            h = heading(S.G.T[-1])
            for k, s in enumerate(np.clip((way - way[-1] + 50) / 40, 0, 1)):
                S.G.T[k] = S.G.T[k].copy()
                S.G.T[k][:2, 3] += s * d * np.array([math.cos(h), math.sin(h)])
            S.loops, self.end = False, way[-1] + b
        elif len(self.lies) == 1 and way[-1] >= self.end:
            S.loops, S.G.T = True, S.G.balance()
        else:
            return False
        self.lies.append(t)
        self.M.number += 1
        return True

    def sense(self):
        M, nav = self.M, self.nav
        if self.shared:
            present = self.S()
            mounting, ready = self.mounting(self.S.f) if present else (np.eye(3), False)
            if present:
                self.monitor.observe(self.S.f.t, self.S.f.innovation, ready)
            hold = self.watch_mast and self.monitor.tripped is not None
            use = ready and not (self.raw_navigation or hold)
            p = self.see(timed_lidar=self.S.local_points(use))
            p.update(mount=mounting, mount_ok=use, mount_applied=use, odom="lio")
        else:
            p = self.see()
            present = self.S is not None and self.S()
        s = self.sim.s
        p["map_pose"] = None
        if self.S is not None:
            f = self.S.f
            if present:
                p["pos"] = f.pose()[:3, 3].copy() if self.shared else f.p.copy()
                p["R"] = f.R.copy()
                p["yaw"], p["lost"] = math.atan2(f.R[1, 0], f.R[0, 0]), f.lost()
                if self.shared and hold:
                    p.update(lost=True, mast_suspect=True, lidar=np.empty((0, 3)))
                if not self.shared:
                    p["mount"], p["mount_ok"] = self.mounting(f)
                if len(f.anew) > self.cuts:
                    self.cuts = len(f.anew)
                    M.gap(*f.anew[-1][2:4])
                    self.last = None
                x = (f.cloud + f.at) if f.cloud is not None and f.info.get("ok", True) else None
            else:
                p["pos"], p["yaw"], p["R"], x = np.zeros(3), 0.0, np.eye(3), None
        else:
            x = p["lidar"]
        T, moved = pose(p["pos"], p["R"]), False
        a = time.perf_counter()
        if x is not None and not p.get("lost") and (self.last is None or np.linalg.norm(T[:3, 3] - self.last[:3, 3]) > KF or np.linalg.norm(log3(T[:3, :3].T @ self.last[:3, :3])) > 0.26):
            self.last = T
            x = x[np.unique(np.floor(x / 0.12).astype(np.int64) @ [1, 4096, 4096 ** 2], return_index=True)[1]]
            self.true.append(np.r_[p["t"], s["pos"], s["R"].ravel()])
            moved = M.keyframe(T, x.astype(np.float32), p["t"])
            moved |= bool(self.wrong) and self.lie(p["t"])
        if M.tiles and (moved or M.number != self.number or M.sure != self.told or self.sent < STAND < p["t"] or p["t"] - self.sent > EVERY):
            nav.new_map(M.prior(), M.p2m(), M.number, M.sure if self.S is None or p["t"] > STAND else False)
            self.maps.append((p["t"], M.number, {True: 2, False: 0}.get(M.sure, 1), moved))
            self.sent, self.number, self.told = p["t"], M.number, M.sure
        self.ms.append(1e3 * (time.perf_counter() - a))
        at, was = (np.nan, np.nan), nav.p2m
        if was is not None:
            at = was[0] * p["pos"][0] - was[1] * p["pos"][1] + was[2], was[1] * p["pos"][0] + was[0] * p["pos"][1] + was[3]
        self.rows.append((p["t"], *at, *s["pos"][:2], s["v"], s["w"], nav.cmd["v"], nav.cmd["w"], nav.number if hasattr(nav, "number") else 0, {True: 2, False: 0}.get(M.sure, 1), *p["pos"], p["yaw"]))
        g = nav._goal_odom()[0] if nav.goal is not None else (np.nan, np.nan)
        self.told_by.append((nav.stopped_by or "", nav.why["state"] if getattr(nav, "why", None) else "", *map(float, g), getattr(getattr(nav, "terrain", None), "ramps", None) is not None))
        return p

    def result(self):
        M, G = self.M, self.M.S.G
        M.flush()
        z = np.array(self.rows, float)
        off = np.hypot(z[:, 1] - z[:, 3], z[:, 2] - z[:, 4])
        true = [pose(q[1:4], q[4:].reshape(3, 3)) for q in self.true]
        wrong, taken = 0, 0
        for x in G.loops:
            A = L.inv(x["D"]) @ L.inv(true[x["t"]]) @ true[x["q"]]
            wrong += np.linalg.norm(A[:3, 3]) > 0.5 or abs(heading(A)) > math.radians(5)
            taken += 1
        seen = off[np.isfinite(off)]
        out = dict(loops=taken, false_loops=int(wrong), end_off=round(float(off[-1]), 2) if np.isfinite(off[-1]) else None,
                   off_median=round(float(np.median(seen)), 2) if len(seen) else None,
                   off_max=round(float(np.max(seen)), 2) if len(seen) else None, keyframes=len(true),
                   maps=len(self.maps), corrected=sum(bool(a[3]) for a in self.maps), cuts=self.cuts, map_ms=[round(float(v), 1) for v in (np.mean(self.ms), np.percentile(self.ms, 99), np.max(self.ms))])
        if self.S is not None:
            out["filter_ms"] = [round(float(v)) for v in (np.median(self.S.ms), np.percentile(self.S.ms, 99))] if self.S.ms else None
        for k, a in enumerate(self.lies):                          # what a map did that was wrong while it said that it was sure
            b = self.lies[k + 1] if k + 1 < len(self.lies) else np.inf
            m, go = (z[:, 0] >= a) & (z[:, 0] < b), z[(z[:, 0] >= a) & (np.abs(z[:, 5]) > 0.1), 0]
            q = [x for x, y in zip(self.told_by, m) if y]
            out["lie" if k == 0 else "after"] = dict(t=a, way=round(float(np.hypot(*np.diff(z[m][:, 3:5], axis=0).T).sum()), 1), seconds=round(0.1 * int(m.sum()), 1), off=round(float(np.nanmax(off[m])), 1),
                                                     until_it_moves=round(float(go[0] - a), 1) if len(go) else None, stopped={w: round(0.1 * sum(x[0] == w for x in q), 1) for w in {x[0] for x in q} if w},
                                                     doing={w: round(0.1 * sum(x[1] == w for x in q), 1) for w in sorted({x[1] for x in q})}, ramps=any(x[4] for x in q),
                                                     touches=[(c["t"], c["thing"], c["kind"]) for c in self.sim.touches if a <= c["t"] < b], rims=[(c["t"], c["obstacle"], round(float(c["speed"]), 2)) for c in self.sim.hits if a <= c["t"] < b])
        n = len(G.odo) - 1
        out["end_off_without_loops"] = round(float(np.linalg.norm((L.flat(true[0]) @ L.inv(L.flat(G.odo[0])) @ G.odo[n])[:2, 3] - true[n][:2, 3])), 2) if true and not self.cuts else None
        # does a corrected map jolt the drive? change of the command in one tick, at the ticks after a new map and at all others
        new = np.r_[False, np.diff(z[:, 9]) != 0]
        near = new.copy()
        near[1:] |= new[:-1]
        near[2:] |= new[:-2]
        for i, k in ((7, "dv"), (8, "dw")):
            q = np.abs(np.r_[0, np.diff(z[:, i])])
            out[k] = {w: [round(float(v), 3) for v in (np.percentile(q[m], 50), np.percentile(q[m], 99), q[m].max())] if m.any() else None for w, m in (("after_map", near), ("else", ~near))}
        # the map against the true one: closed cells that lie at a true wall within 0.2 m, true walls beside the way that are closed in it
        from scipy.ndimage import distance_transform_edt
        t = self.P.w.prior
        # The observer can start blind. No fabricated free-space cells and
        # no comparison to a true wall until at least one tile exists.
        m = M.prior() if M.tiles else dict(occ=np.zeros((0, 0), bool), origin=t["origin"], cell=t["cell"])
        i, j = np.nonzero(m["occ"])
        x, y = m["origin"][0] + (j + 0.5) * m["cell"], m["origin"][1] + (i + 0.5) * m["cell"]
        solid = t["occ"] | (t["step"] > 0.06) if "step" in t else t["occ"]
        d = distance_transform_edt(~solid) * t["cell"]
        a, b = ((y - t["origin"][1]) / t["cell"]).astype(int), ((x - t["origin"][0]) / t["cell"]).astype(int)
        k = (a >= 0) & (b >= 0) & (a < d.shape[0]) & (b < d.shape[1])
        out["closed_at_a_true_wall"] = round(float((d[a[k], b[k]] < 0.2).mean()), 3) if k.any() else None
        return out, dict(rows=z, true=np.array(self.true), maps=np.array(self.maps, float), told_by=json.dumps(self.told_by), loops=json.dumps([dict(t=int(x["t"]), q=int(x["q"])) for x in G.loops]), occ=m["occ"], origin=m["origin"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mission"), ap.add_argument("out")
    ap.add_argument("--full", action="store_true"), ap.add_argument("--filter", action="store_true")
    ap.add_argument("--leg"), ap.add_argument("--until", type=float, default=1e9), ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--wrong", type=lambda q: [float(v) for v in q.split(",")])
    ap.add_argument("--shared", action="store_true")
    ap.add_argument("--raw-navigation", action="store_true")
    ap.add_argument("--watch-mast", action="store_true")
    ap.add_argument("--edge-watch", type=float)
    ap.add_argument("--mount-deg", type=lambda q: [float(v) for v in q.split(",")])
    ap.add_argument("--bend", type=lambda q: [float(v) for v in q.split(",")])
    a = ap.parse_args()
    for setting, n in [(a.mount_deg, 3), (a.bend, 4)]:
        if setting is not None and (len(setting) != n or not np.isfinite(setting).all()):
            ap.error('bad rotation or time')
    P = play.Play(a.mission, a.full, a.seed, leg=a.leg and a.leg.split(","))
    W = Together(P, a.filter, a.seed, a.wrong, shared=a.shared, mount=a.mount_deg, bend=a.bend,
                 raw_navigation=a.raw_navigation, watch_mast=a.watch_mast, edge_watch=a.edge_watch)
    wall, kept = 0.0, 0
    while True:
        r = P.run(min(P.sim.t + 10, a.until))
        wall, bad = wall + r["wall"], [e for e in P.done if not e["ok"]]
        q = np.array(W.rows)[-600:]
        if len(q) == 600 and np.ptp(q[:, 3:5], axis=0).max() < 0.5 and kept < 2:      # a minute on one spot: what it was decided on, for autonomy/tools/standview.py
            kept += 1
            f = P.nav._keep_stand(os.path.dirname(os.path.abspath(a.out)), "a minute on one spot", P.sim.t)
            print("a minute on one spot, kept in", f, "commands v, w (least, most):", q[:, 7:9].min(0).round(2), q[:, 7:9].max(0).round(2), "sure", set(q[:, 10]), P.nav.why, flush=True)
        if P.i >= len(P.steps) or P.sim.t >= a.until - 1e-6 or len(bad) >= 2:         # two steps given up: the rest would only wait
            break
    out, keep = W.result()
    out = dict(mission=a.mission, seed=a.seed, physics=r["physics"], pose="filter" if a.filter else "model", finished=r["finished"], seconds=r["seconds"], driven=r["driven"], shortest=r["shortest_way"], falls=r["falls"], touches=len(r["touches"]),
               robot_moved_people=r["people"]["robot_moved"], steps=f"{sum(e['ok'] for e in r['steps'])}/{len(P.steps)}", arrived_off=[e["off"] for e in r["steps"]], wall=round(wall), **out)
    if a.shared:
        out.update(timed_sweep=True, use_mount=not a.raw_navigation, simulated_mount_deg=a.mount_deg, simulated_bend=a.bend)
        out.update(watch_mast=a.watch_mast, tilt_alarm_s=W.monitor.tripped)
        if a.edge_watch is not None:
            out.update(edge_range_m=a.edge_watch, edge_budget_m=W.monitor.height, tilt_alarm_reason=W.monitor.reason)
            keep.update(height=np.asarray(W.monitor.geometry, dtype=float).reshape(-1, 4))
        keep.update(scans=np.asarray(W.S.stats, dtype=float).reshape(-1, 7),
                    innovations=np.asarray(W.monitor.rows, dtype=float).reshape(-1, 10))
    print(json.dumps(out))
    np.savez_compressed(a.out, **keep, out=json.dumps(out))


if __name__ == "__main__":
    main()
