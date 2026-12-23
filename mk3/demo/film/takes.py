"""
Recordings for the film that need only the low-level controller: real controller, full physics, the visible world. What needs eyes and a
planner (crossing, people, cafe, desk, lane, sensors) is recorded by autonomy/play.py --full --rec.

    python3 takes.py [unfold,kerb,ramp,push,getup]      -> demo/rec/<name>.json; prints how each one went

Drives with the released controller of the shot ("controller" in film.json, a folder in autonomy/tools). Not released yet: with mk3/control as it is
now, for drafts only (render.py refuses it at quality final). GYRA_MK3_SNAPSHOT=<folder with control/, sim/, spec.py>: with that one.

For a diagnostic run on a rebuilt CAD, GYRA_MK3_MASSES=<mass_properties.json from to_sim.py>.
The snapshot keeps its own battery, sensors and controller. Such takes are separate from release recordings.
GYRA_MK3_MAPPED=1 with GYRA_MK3_MASSES runs the cold-start recovery diagnostic with wheel odometry and
simulated depth images. Output goes to demo/rec/candidate/mapped/. It has no valid pre-fall map.

Nothing here moves the robot by hand. Outside causes are written into the recording (info.outside): the kick that sends the football.
"""
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); MK3 = os.path.join(HERE, "..", ".."); HOME = os.path.abspath(os.environ.get("GYRA_MK3_SNAPSHOT") or MK3)      # whose controller and model
sys.path[:0] = [os.path.join(HOME, x) for x in ("sim", "control", "")] + [os.path.join(MK3, x) for x in ("demo", "bench", "demo/world", "autonomy", "")]
import model  # noqa: E402,F401      before anything that would look for it in mk3/sim
import campus as C  # noqa: E402
import filmspec as FS  # noqa: E402
import layout as L  # noqa: E402
import lowlevel as LL  # noqa: E402
import worlds  # noqa: E402
from play import Loads  # noqa: E402
import steps  # noqa: E402
from record import Recorder  # noqa: E402

DT = 0.002

def walker(x, y, heading, v, t0=0.0):
    """Person who walks straight ahead and passes (x, y) at t0."""
    return lambda t: (x + math.cos(heading) * v * (t - t0), y + math.sin(heading) * v * (t - t0), float(L.ground(x, y)), heading, v)


# seconds, start (x, y, heading), speed over time, people, extras. Everything must stay inside layout.CORRIDOR on the square: outside it the stones
# of the picture are not the ground of the physics
V = 0.5                                                          # m/s on ground the robot does not know (decided 23 December; over edges it has seen 0.4: the controller does that)
TAKES = dict(
    unfold=dict(T=7.0, at=(L.X_BAND + 1.0, -8.6, 0.0), stowed=True, request=lambda t: "unfold" if t > 2.2 else "fold", v=lambda t: 0.0),
    kerb=dict(T=9.0, ends=L.X_KERB + 1.0, at=(L.X_KERB - 1.8, -2.4, 0.0), v=lambda t: V if t > .6 else 0, people=[walker(L.X_KERB + 3.2, 1.35, -math.pi / 2, 1.25, 6.4)]),
    ramp=dict(T=18.0, ends=L.X_SQ + 4.5, at=(L.X_RAMP - 1.0, sum((L.RAMP["y0"], L.RAMP["y1"])) / 2, 0.0), v=lambda t: V if t > .6 else 0),
    push=dict(T=7.0, ends=L.X_SQ + 3.0, at=(L.X_SQ + 0.75, -1.1, 0.0), v=lambda t: V if t > .6 else 0, kick=dict(t=1.5, to=(-.35, -.16, .02), v=6.0, body="ball0")),      # to: where the ball meets the robot, from its axle's middle
    getup=dict(T=8.0, at=(L.X_BAND + 1.0, -8.6, 0.0), stowed=True, roll=math.radians(100), v=lambda t: 0.0))


def side_release(m, d, ground):
    """Release the folded robot from rest at first contact, without preload or a free fall.
    Solve for the height only. Unrelated contacts in the town must not support the robot.
    """
    import mujoco
    mine = m.body_rootid[m.geom_bodyid] == m.body("base").id

    def support(z):
        d.qpos[2] = z
        mujoco.mj_forward(m, d)
        pair = d.contact.geom
        external = mine[pair[:, 0]] ^ mine[pair[:, 1]]
        return pair[external & (d.contact.dist <= 0.)]

    # Bracket the support of the convex wheel near the full sphere radius.
    lo, hi = ground + model.S.R_FREE * .001, ground + model.S.WIDTH * .001
    if len(support(hi)) or not len(support(lo)):
        raise ValueError("side release needs open ground under a folded wheel")
    while hi - lo > 1e-7:
        mid = (lo + hi) / 2
        if len(support(mid)):
            lo = mid
        else:
            hi = mid
    pairs = support(lo)
    names = {m.geom(g).name for g in pairs[mine[pairs]]}
    if not names or not names <= {"wheelL", "wheelR", "capL", "capR"}:
        raise ValueError(f"side release would rest on {names}")
    support(hi)   # free side of the bracket, less than 0.1 micrometre above first touch
    return hi - ground


def run(name, k):
    import mujoco
    G = C.geoms(); h = C.height(G); x, y, yaw = k["at"]
    candidate = os.environ.get("GYRA_MK3_MASSES")
    r = C.robot(G, pos=(x, y, .4), masses=model.load_masses(candidate))
    worlds.place(r, h, x, y, yaw, standing=not k.get("stowed"))
    m, d = r.m, r.d
    info = dict(take=name)
    if candidate:
        info["candidate_mass_file"] = FS.sha(candidate)
    if "roll" in k:                                              # lies on its side: turned about the way it looks, resting on the ball's outline
        info["release_roll_deg"] = math.degrees(k["roll"])
        a = k["roll"] / 2
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        d.qpos[3:7] = [cy * math.cos(a), cy * math.sin(a), sy * math.sin(a), sy * math.cos(a)]
        info["release_height_m"] = side_release(m, d, float(h(x, y)))
        print(f"{name}: axle {1000 * info['release_height_m']:.4f} mm above ground at release", flush=True)
    c = LL.LowLevel(); W = Loads(r); kick = k.get("kick"); R = Recorder(r, G, info=info); t0 = time.time(); modes = []; lean = pitch = speed = 0.0; hit = None
    observer = None
    if os.environ.get("GYRA_MK3_MAPPED") == "1" and "roll" in k:
        if not candidate or k.get("people"):
            raise ValueError("mapped recovery is a static-town diagnostic requiring GYRA_MK3_MASSES")
        from mapped import Mapped
        observer = Mapped(r, c)
        info["mapped"] = observer.logs
    for i in range(int(k["T"] / DT)):
        t = i * DT; s = r.state()
        if kick and i == round(kick["t"] / DT):                  # the kick: the ball leaves the foot of somebody out of the picture
            b = m.body(kick["body"]).id; w = m.jnt_dofadr[m.body_jntadr[b]]; off = m.geom_pos[m.body_geomadr[b]].copy(); rad = float(m.geom_size[m.body_geomadr[b]][0]); mass = float(m.body_mass[b])
            p0 = d.xpos[b] + d.xmat[b].reshape(3, 3) @ off; bx, by = p0[:2]; T = math.hypot(d.qpos[0] - bx, d.qpos[1] - by) / kick["v"]; k["air"] = .5 * 1.2 * .43 * math.pi * rad ** 2      # drag of a football below its critical speed (12 m/s)
            to = d.qpos[:3] + kick["to"] + [s["v"] * T, 0, 0]; v0 = (to - p0) / T + [0, 0, 4.905 * T]
            for _ in range(20):                                  # the kick that brings it there against gravity and air
                q, v = p0.copy(), v0.copy()
                for _ in range(round(T / DT)): v += DT * (np.array([0, 0, -9.81]) - k["air"] / mass * np.linalg.norm(v) * v); q += DT * v
                v0 += (to - q) / T
            d.qvel[w:w + 6] = *v0, 0, 0, 0; u = v0 * [1, 1, 0]; u /= np.linalg.norm(u); speed = float(v0[:2] @ u[:2]); mujoco.mj_forward(m, d)
            info["outside"] = f"{kick['body']} kicked at t = {t:.2f} s with {np.linalg.norm(v0):.1f} m/s from where it lies, ({bx:.2f}, {by:.2f})"
        if kick and t > kick["t"] and "left" not in k:               # the bounce itself lies between two steps: it shows in the ball's speed
            X = d.xmat[b].reshape(3, 3); v = d.qvel[w:w + 3] + np.cross(X @ d.qvel[w + 3:w + 6], X @ off); d.xfrc_applied[b, :3] = -k["air"] * np.linalg.norm(v) * v; q = d.xpos[b] + X @ off; far = math.hypot(q[0] - d.qpos[0], q[1] - d.qpos[1])
            if not any(b in (m.geom_bodyid[x.geom1], m.geom_bodyid[x.geom2]) for x in d.contact[:d.ncon]): k["fast"] = float(np.linalg.norm(v)); k["free"] = t      # the last moment without a contact
            if hit is None and v[:2] @ u[:2] < .5 * speed and far < .6: hit, came = t, k["fast"]; info["hit"] = round(k["free"] + DT, 3)
            if hit is not None and t > hit + .15 and "left" not in k: k["left"] = 1; info["outside"] += f", hits the robot at t = {hit:.2f} s with {came:.1f} m/s, 0.15 s later it rolls away with {np.hypot(*v[:2]):.1f} m/s, {1e3 * k.get('ball', 0):.1f} mm deep at most"
            k["ball"] = max(k.get("ball", 0), -min((float(x.dist) for x in d.contact[:d.ncon] if b in (m.geom_bodyid[x.geom1], m.geom_bodyid[x.geom2])), default=0.0))
            speed = float(v[:2] @ u[:2])
        if observer:
            tau = observer.control(i, s)
        else:
            # Isolated low-level test. No range map here. The bollards invalidate an
            # open-space recovery assumption even when no pedestrians are present.
            near = min((math.hypot(q[0] - d.qpos[0], q[1] - d.qpos[1])
                        for q in (f(t) for f in k.get("people", []))), default=9.0)
            c.free, c.arms_free, c.around = (9.0, 9.0), near > 1.2, near
            tau = c.step(s, k["v"](t), 0.0, DT, h, request=k["request"](t) if "request" in k else None)
        r.apply(tau, c.mast); r.step(); W.step(r, t, d.xpos[m.body("base").id], c.mode)      # what the parts carry, below 15 Hz, by the rule of every other run
        if kick and r.deepest > .0005 and "deep" not in k:
            x = min(d.contact[:d.ncon], key=lambda x: x.dist); k["deep"] = 1; print(f"  {name}: something sinks in at t = {t:.3f} s: {m.geom(x.geom1).name} / {m.geom(x.geom2).name} {1e3 * x.dist:.1f} mm at {np.round(x.pos, 2)}")
        if c.mode == "getup" and not observer:
            info["assumed_recovery_clearance"] = True
        if not modes or modes[-1][1] != c.mode: modes.append((round(t, 2), c.mode))
        for f in k.get("people", []):
            q = f(t); gap = math.hypot(q[0] - d.qpos[0], q[1] - d.qpos[1])
            if gap < .75: raise SystemExit(f"{name}: a person is {gap:.2f} m from the robot at t = {t:.1f} s: nobody here gives way")
        lean, pitch = max(lean, abs(s["lean"])) if t > 1 else 0, max(pitch, abs(s["pitch"])) if t > 1 else 0
        R.tick(mast=r.mast, people=[f(t) for f in k["people"]] if "people" in k else None, s=s)
    if kick and hit is None: raise SystemExit(f"{name}: the ball missed")
    p = d.xpos[m.body("base").id]; W_ = W.result(); info.update(modes=modes, loads=W_); f = os.path.join(HERE, "..", "rec", "candidate" if candidate else "", name + ".json"); why = []
    if observer:
        f = os.path.join(os.path.dirname(f), "mapped", name + ".json")
    os.makedirs(os.path.dirname(f), exist_ok=True)
    if R.out["scrapes"]: why.append(f"the body touches: {R.out['scrapes']}")
    if reason := FS.load_limits(R.out): why.append(reason)
    if "roll" in k and modes[-1][1] != "drive": why.append("did not return to drive after the fall")
    if k.get("ends") and (modes[-1][1] != "drive" or p[0] < k["ends"]): why.append(f"not over it: ends in mode {modes[-1][1]} at x {p[0]:.2f}, wanted driving beyond {k['ends']:.2f}")
    R.save(f + ".new"); st = [x for x in steps.recording(FS.load(f + ".new")) if x[1] > x[2]]
    why += [f"{w}: {a:.4f} (limit {lim}) at {t:.2f} s does not fit its speed" for w, a, lim, t in st]; os.replace(f + ".new", f if not why else f[:-5] + "_failed.json")
    print(f"{name:7s} ends at ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}), {modes}, largest pitch {math.degrees(pitch):.1f}, lean {math.degrees(lean):.1f} deg, loose things sink {1e3 * r.deepest:.2f} mm at most, {info.get('outside', '')} ({time.time() - t0:.0f} s)")
    print(f"        N below 15 Hz (once at most / often): front tip {W_['front']}, rear tip {W_['rear']} (515 / 383), sideways {W_['side']} (90), wheel on an edge {W_['edge']} (820 / 600), over the second limit {W_['over']}, at {W_['at']}")
    print(f"        N on a wheel below 100 Hz (once at most / often {FS.FLAT[1]} / {FS.FLAT[0]}): " + ", ".join(f"{a[-1]} {x[1]} at {x[0]:.2f} s" for a, x in R.out["press"].items()))
    print("        every step fits its speed" if not st else "", *[f"FAILED: {w}, kept as {name}_failed.json" for w in why], sep="\n" if why else "", flush=True); return not why



if __name__ == "__main__":
    names = sys.argv[1].split(",") if len(sys.argv) > 1 else list(TAKES)
    if os.environ.get("GYRA_MK3_SNAPSHOT"): sys.exit(0 if all([run(n, TAKES[n]) for n in names]) else 1)
    F, by, ok = FS.plan(), {}, True
    for n in names:
        choices = {s["controller"] for s in F["shots"] if s["rec"] == n}
        if len(choices) > 1:
            raise SystemExit(f"{n}: conflicting controllers {sorted(choices)}")
        by.setdefault(next(iter(choices), F.get("controller", "c6")), []).append(n)
    for c, L_ in by.items():                                     # a controller each, a process each
        home = os.path.join(FS.RELEASED, c); there = os.path.isdir(os.path.join(home, "control")); print(f"{', '.join(L_)}: controller {c}" if there else f"{', '.join(L_)}: {c} IS NOT RELEASED YET, takes for drafts with mk3/control as it is now", flush=True)
        ok &= subprocess.run([sys.executable, os.path.abspath(__file__), ",".join(L_)], env={**os.environ, "GYRA_MK3_SNAPSHOT": home if there else MK3}).returncode == 0
    sys.exit(0 if ok else 1)
