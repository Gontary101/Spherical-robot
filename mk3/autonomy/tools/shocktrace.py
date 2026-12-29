"""Why the parcel is shaken: mission in full physics; around every shock over LIMIT g the commands, the attitude and who touched the ground how hard.
    shocktrace.py <mission> <until s> [limit g] [seed]"""
import os, sys, math, collections
sys.path.insert(0, os.environ.get("AUT", os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import mujoco, numpy as np, play
LIMIT = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
P = play.Play(sys.argv[1], True, int(sys.argv[4]) if len(sys.argv) > 4 else 0)
sim, B, last, n = P.sim, collections.deque(maxlen=24), [None, -9.0, 0], [0]
m, d = sim.r.m, sim.r.d
name = lambda g: (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or str(g))  # noqa: E731
low = {name(g) for g in range(m.ngeom) if name(g).startswith(("wheel", "tip"))}
after, adv, cmd = sim._after, sim.advance, [0, 0, 0]


def advance(v, w, T, hold=False, request=None):
    cmd[:] = v, w, hold
    return adv(v, w, T, hold=hold, request=request)


def hook(s0):
    after(s0)
    if sim.k % 5:
        return
    v = d.cvel[sim.pay]
    v = v[3:] + np.cross(v[:3], d.xipos[sim.pay] - d.subtree_com[m.body_rootid[sim.pay]])
    a = (v - last[0]) / 0.01 / 9.81 if last[0] is not None else np.zeros(3)
    last[0] = v.copy()
    F, f = collections.Counter(), np.zeros(6)
    for i in range(d.ncon):
        for g, o in (d.contact[i].geom, d.contact[i].geom[::-1]):
            if name(g) in low:
                mujoco.mj_contactForce(m, d, i, f)
                F[name(g) + ">" + name(o)] += f[0]
    s = sim.s
    B.append((sim.t, float(np.linalg.norm(a)), a.round(1).tolist(), cmd[0], s["v"], cmd[1], s["w"], cmd[2], math.degrees(s["pitch"]), math.degrees(s["lean"]), {k: round(q) for k, q in F.items()}))
    if B[-1][1] > LIMIT and sim.cargo > 0 and sim.t > last[1] + 0.3:
        last[1], last[2] = sim.t, 8
    if last[2]:
        last[2] -= 1
        if last[2] == 0:
            n[0] += 1
            print(f"SHOCK at {sim.plane_xy().round(2)}: {P.mis.explain()['text']}")
            for b in B:
                print("   %.2f  %.2f g %s  v %.2f>%.2f w %.2f>%.2f hold %d pitch %.1f lean %.1f %s" % b)


sim._after, sim.advance = hook, advance
r = P.run(float(sys.argv[2]))
print("shocks over %.1f g: %d" % (LIMIT, n[0]), {k: v for k, v in r.items() if k in ("finished", "score", "seconds", "driven", "falls", "ms")})
for q in r["steps"]:
    print("  ", q)
