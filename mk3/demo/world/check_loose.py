"""Proof that loose things never sink into anything: the robot drives into them, throws them over and presses them against a bollard, the
kerb and a wall, at 0.5 and 1.0 m/s, and the depth of every contact of every loose body is read after every 2 ms step (a film frame is one of
those steps, at the pose that is recorded).

    python3 mk3/demo/world/check_loose.py [cone ...]      kinds: cone chair carton parcel crate ball wetsign; exit code 1 above LIMIT
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE] + [os.path.join(HERE, "..", "..", d) for d in ("", "demo", "sim", "control")]
import mujoco  # noqa: E402

import campus as C  # noqa: E402

LIMIT = 0.5e-3                                              # m
SOFT = dict(ball=4e-3)                                      # a football is really pressed in while it moves: 2.2 mm for every m/s;
CAUGHT = 15e-3                                              # and between robot and bollard: 35 kg at 1 m/s on 52 N/mm are 13 mm
THING = dict(cone="cone0", chair="chair00", carton="carton0", parcel="parcel0", crate="crate0", ball="ball0", wetsign="wetsign0")
# place: where the thing stands, where the robot starts, its heading; the obstacle behind the thing
PLACES = dict(bollard=((4.10, 1.6), (6.2, 1.6), math.pi), kerb=((2.35, 0.0), (0.3, 0.0), 0.0), open=((-0.9, -2.2), (-3.0, -2.2), 0.0),
              edge=((3.75, 0.0), (6.0, 0.0), math.pi))      # pushed over the kerb: falls 120 mm onto the street
# place, m/s, m beside the middle of the robot, seconds, turn of the thing, lean of the thing (it falls over before the robot comes)
RUNS = [("bollard", 0.5, 0.0, 5, 0.4, 0.0), ("bollard", 1.0, 0.0, 5, 0.4, 0.0), ("bollard", 0.5, 0.12, 5, 0.4, 0.0), ("bollard", 1.0, 0.12, 5, 0.4, 0.0),
        ("bollard", 1.0, 0.26, 5, 0.4, 0.0), ("bollard", 0.5, 0.0, 6, 0.0, 1.0), ("bollard", 1.0, 0.0, 6, 0.0, 1.0), ("bollard", 0.5, 0.05, 6, 1.5, 1.0),
        ("bollard", 1.0, 0.05, 6, 1.5, 1.0), ("kerb", 0.5, 0.1, 5, 0.4, 0.0), ("kerb", 1.0, 0.1, 5, 0.4, 0.0), ("kerb", 1.0, 0.26, 5, 0.4, 0.0),
        ("open", 1.0, 0.0, 5, 0.4, 0.0), ("open", 1.0, 0.26, 5, 0.4, 0.0), ("edge", 0.5, 0.0, 8, 0.0, 0.0), ("edge", 1.0, 0.05, 8, 0.4, 0.0), ("edge", 1.0, 0.26, 8, 0.4, 0.0)]


def limit(kind, place):
    return LIMIT if kind not in SOFT else CAUGHT if place == "bollard" else SOFT[kind]


def run(G, h, kind, place, v, off, T=5.0, turn=0.4, lean=0.0):
    import lowlevel
    import worlds
    (x, y), (rx, ry), yaw = PLACES[place]
    r = C.robot(G, pos=(rx, ry, 0.4))
    m, d = r.m, r.d
    body = THING[kind]
    B = m.body(body).id
    a = m.jnt_qposadr[m.body(body).jntadr[0]]
    worlds.place(r, h, rx, ry + off, yaw, True)
    d.qpos[a + 3:a + 7] = C._q(0.0, lean, turn)
    mujoco.mj_kinematics(m, d)
    u = np.linspace(-0.3, 0.3, 25)
    low = min(p[2] - q for p, q in zip(d.geom_xpos[m.geom_bodyid == B], [_down(m, d, g) for g in np.flatnonzero(m.geom_bodyid == B)]))
    d.qpos[a:a + 3] = x, y, float(np.max(h(x + u[:, None], y + u[None]))) + d.xpos[B][2] - low + 0.002                  # let down from 2 mm
    mujoco.mj_forward(m, d)
    start = d.xpos[B].copy()
    loose = np.array([m.body(i).name in {g["body"] for g in G if g.get("dyn")} for i in range(m.nbody)])[m.geom_bodyid]
    mine = m.geom_bodyid == B
    robot = np.zeros(m.ngeom, bool)
    robot[[g for g in range(m.ngeom) if m.geom_bodyid[g] in r.bid.values()]] = True
    ll = lowlevel.LowLevel(r.mass)
    deep, where, tilt, pressed, frames, t0 = 0.0, "", 1.0, 0, 0.0, 0.0
    for k in range(int(T / 0.002)):
        r.apply(ll.step(r.state(), v if k > 250 else 0.0, 0.0, 0.002, h))
        t = time.thread_time()
        r.step()
        t0 += time.thread_time() - t
        g, z = d.contact.geom, d.contact.dist
        q = loose[g].any(1)
        if q.any():
            i = np.flatnonzero(q)[z[q].argmin()]
            if -z[i] > deep:
                deep, where = -float(z[i]), " x ".join(m.geom(n).name for n in g[i])
            frames = max(frames, -float(z[i]) if k % 8 == 0 else 0.0)
            e = mine[g].any(1) & (z < 5e-4)
            pressed += bool((e & robot[g].any(1)).any() and (e & (np.abs(d.contact.frame[:, 2]) < 0.5) & ~robot[g].any(1)).any())
        tilt = min(tilt, float(d.xmat[B][8]))
    return dict(kind=kind, place=place, v=v, off=off, moved=float(np.linalg.norm(d.xpos[B][:2] - start[:2])), tilt=math.degrees(math.acos(max(-1.0, min(1.0, tilt)))),
                pressed=pressed * 0.002, deep=deep, frames=frames, where=where, speed=T / t0, refined=r.refined, steps=r.steps)


def _down(m, d, g):
    """Reach of a geom below its middle."""
    s, R = m.geom_size[g], np.abs(d.geom_xmat[g].reshape(3, 3)[2])
    t = m.geom_type[g]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        return float(R @ s)
    if t == mujoco.mjtGeom.mjGEOM_SPHERE:
        return float(s[0])
    return float(R[2] * s[1] + s[0] * (1.0 if t == mujoco.mjtGeom.mjGEOM_CAPSULE else math.sqrt(max(0.0, 1 - R[2] ** 2))))


def main(kinds):
    G = C.geoms()
    h = C.height(G)
    R = []
    print("thing    against  m/s  offset   moved  tilted  pressed   deepest: any step  60 Hz frames (mm)")
    for kind in kinds:
        for place, v, off, T, turn, lean in RUNS:
            q = run(G, h, kind, place, v, off, T, turn, lean)
            R.append(q)
            print(f"{kind:8s} {place:8s} {v:3.1f}  {off:4.2f} m  {q['moved']:5.2f} m  {q['tilt']:4.0f}  {q['pressed']:6.2f} s  {1e3 * q['deep']:8.2f}  {1e3 * q['frames']:8.2f}   {q['where']}"
                  f"{' <-- too deep' if q['deep'] > limit(kind, place) else ''}", flush=True)
    bad = [q for q in R if q["deep"] > limit(q["kind"], q["place"])]
    hard = [q for q in R if q["kind"] not in SOFT] or R
    w = max(hard, key=lambda q: q["deep"])
    dent = max([q["deep"] for q in R if q["kind"] in SOFT] or [0.0])
    print("RESULT", "FAIL" if bad else "PASS", f"{len(R)} runs, deepest {1e3 * w['deep']:.2f} mm ({w['kind']}, {w['place']}, {w['v']} m/s), limit {1e3 * LIMIT:.1f} mm; football pressed in by"
          f" {1e3 * dent:.2f} mm, limit {1e3 * SOFT['ball']:.0f} mm, {1e3 * CAUGHT:.0f} against a bollard; {sum(q['refined'] for q in R)} short steps beside {sum(q['steps'] for q in R)} of 2 ms")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or list(THING)))
