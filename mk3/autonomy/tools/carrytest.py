"""carrytest.py <scenario> <first> <n> [seed0]: on its way the robot is picked up, held for 3 s, set down 5 m back on its own way and turned round. Kinematic.
A stand-in tells what the localisation would: "lost" as long as it is in hands (slam/lio.py LIO.lost), a frame of the odometry that has jumped, then "not sure"
for 4 s (slam/mapper.py Mapper.sure), then where the new frame lies in the map. Asked: stands all the time, plans anew from the new place, arrives, touches nothing."""
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 2)[0])
import bench  # noqa: E402
import mujoco  # noqa: E402

HANDS, UNSURE, BACK, TURN = 3.0, 4.0, 5.0, 2.4


def rot(p, T):
    c, s, x, y = T
    return np.array([c * p[0] - s * p[1] + x, s * p[0] + c * p[1] + y])


def run(sc, ep, seed0):
    w, sim, au = bench.make_run(sc, ep, seed0, kin=True)
    goal, T, jump = w.to_world([*w.goal, 0.0])[:2], (1.0, 0.0, 0.0, 0.0), 1.9     # T: from the simulator's estimate into the frame the robot gets
    cmd = dict(v=0.0, w=0.0, hold=True, request=None)
    track, taken, moved, told, stood = [], None, 0.0, False, True

    def p2m():
        """From the robot's odometry frame into the map (= world), as the mapper would find it, from what the scan shows."""
        p, s = sim.odo.pose(), sim.s
        d = s["yaw"] - p[3] - math.atan2(T[1], T[0])
        q, c, n = rot(p, T), math.cos(d), math.sin(d)
        return c, n, s["pos"][0] - (c * q[0] - n * q[1]), s["pos"][1] - (n * q[0] + c * q[1])

    au.new_map(None, p2m(), 0, True)
    while sim.t < w.tmax + 30.0:
        q = sim.plane_xy().copy()
        track.append(q)
        gone = np.r_[0.0, np.cumsum(np.hypot(*np.diff(np.array(track), axis=0).T))] if len(track) > 1 else [0.0]
        if taken is None and gone[-1] > BACK + 1.0:
            taken = sim.t
            k = int(np.argmin(np.abs(gone[-1] - gone - BACK)))
            d, a = sim.r.d, sim.s["yaw"] + TURN
            d.qpos[:2] = track[k]
            z = d.qpos[3:7].copy()
            mujoco.mju_mulQuat(d.qpos[3:7], np.array([math.cos(TURN / 2), 0, 0, math.sin(TURN / 2)]), z)
            d.qvel[:] = 0.0
            sim.v = sim.om = 0.0
            mujoco.mj_forward(sim.r.m, d)
            sim.s = sim.r.state()
            c, s = math.cos(jump), math.sin(jump)
            T = c, s, 3.0, -7.0
            au.new_map(None, None, 1, False)
            at = track[k], a
        p = sim.sense()
        R = np.array([[T[0], -T[1], 0], [T[1], T[0], 0], [0, 0, 1]])
        p["pos"][:2], p["yaw"], p["R"] = rot(p["pos"], T), math.remainder(p["yaw"] + math.atan2(T[1], T[0]), 2 * math.pi), R @ p["R"]
        p["map_pose"], p["lost"] = None, taken is not None and sim.t < taken + HANDS
        if taken is not None and not told and sim.t > taken + HANDS + UNSURE:
            au.new_map(None, p2m(), 1, True)
            told = True
        new = au.step(p)
        sim.let(au, new)
        sim.height = lambda x, y: au.map.height(T[0] * x - T[1] * y + T[2], T[1] * x + T[0] * y + T[3])  # noqa: B023
        if taken is not None and not told:
            stood &= new["hold"] and new["v"] == new["w"] == 0.0
            moved = max(moved, float(np.hypot(*(sim.plane_xy() - at[0]))))
        end = sim.advance(cmd["v"], cmd["w"], bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
        cmd = new
        end = end or sim.advance(cmd["v"], cmd["w"], bench.TICK - bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
        if end or np.linalg.norm(sim.plane_xy() - w.goal) < w.goal_r:
            break
    ok = not end and taken is not None and np.linalg.norm(sim.plane_xy() - w.goal) < w.goal_r
    print(f"{sc}/{ep}: {'collision' if end else 'arrived' if ok else 'NOT ARRIVED' if taken else 'never carried'} at {sim.t:.1f} s; picked up at {taken}, stood {stood}, moved {100 * moved:.0f} cm "
          f"while not sure | {[(q['t'], q['state'], q['why'][:60]) for q in au.log if q['t'] >= (taken or 0) - 0.1][:7]}", flush=True)
    return None if taken is None else ok and stood and moved < 0.1


if __name__ == "__main__":
    sc, a, n = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    good = [run(sc, k, int(sys.argv[4]) if len(sys.argv) > 4 else 500) for k in range(a, a + n)]
    good = [q for q in good if q is not None]                      # (shorter ways than 6 m: never picked up)
    print(f"{sum(good)} of {len(good)}")
