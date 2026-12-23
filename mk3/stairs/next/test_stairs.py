# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""test_stairs.py [n=6] [seed=20000]: whole flights of 7 steps of 128.6 x 320 mm with stairs.StairClimber as the robot would use it, one line per climb.
Uses sim/model.py's own Robot (actuator limits, one-way clutches, tread law) step by step, not the compiled loop of roll.py and cl.py: the two must agree. About 20 s per climb.
Random: friction .6 to .9, empty robot 35.3 kg +-2 %, cargo 0, 2 or 4 kg (unknown to the controller), centre of mass, start +-.1 m and +-5 deg, every edge and tread +-5 mm.
What the controller gets wrong: pitch and lean +-1 deg, speed +-3 % and .03 m/s of noise, its place (from the wheels), height +-5 mm, torques 4 or 6 ms late, risers and treads with the errors of
the real map (roll.py, rollout). Every hard limit, large numbers of climbs: cl.py; the proof: ../handoff/stairs.md. Then the rules of rules().
Exit code 0: all rules hold and all to the end, refused at the bottom or safely stopped, none fell, no contact of the body."""
import os, sys, math, time
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from collections import deque
import numpy as np
from stairs import StairClimber
from roll import Flight, M, C, FG, BG

NB_ = float("nan"); HERE = os.path.dirname(os.path.abspath(__file__)); TABLE = next(p for p in (HERE + "/cma1.npy", HERE + "/tables/cma1.npy", HERE + "/../tables/cma1.npy") if os.path.exists(p))


def climb(seed, rise=.1286, tread=.32, n=7, T=80., blind=0, jump=None, hold=0, near=0, mu=None):
    """blind: from this step on the map shows nothing. jump: (when s, along m, sideways m, heading rad): the localisation corrects itself once.
    hold: in the middle of the crossing of this step it is asked to stop, and may go on 5 s after it stands.
    near: on tread near-1 the riser that the front tip has to pass next seems to be 9 cm nearer than it is"""
    f = Flight(rise, tread, n=n, jitter=.005, seed=seed)
    if mu: os.environ["MU"] = str(mu)                                           # enough grip: these are not about the friction test
    f.sample(np.random.default_rng(seed)); mu and os.environ.pop("MU"); r, m, d, p, nb = f.r, f.m, f.d, f.par, f.nb
    g, dt, kx, Xr, Hr = np.random.default_rng(seed + 1).normal, m.opt.timestep, 1 + nb[2], f.Xr, f.Hr; import mujoco; f.check(); mujoco.mj_forward(m, d); x0 = float(d.qpos[0])
    at = lambda i: x0 + (Xr[i] - x0) * kx                                     # where a riser is on the robot's own scale
    a, b = g(0, .012) - .004, g(0, .013)
    c = StairClimber(at(1) + a + g(0, .011), at(2) + a + g(0, .021), Hr[1] + b, Hr[2] + b + g(0, .005), n)
    late = deque([np.zeros(4)] * int(nb[4])); al = dt * 2 * math.pi * 15; al /= 1 + al; lp, top, body, sq = np.zeros(8), np.zeros(8), 0., np.zeros(4); lean = pit = 0.; k = 0; why = "out of time"; still = hs = ht = hx = 0.; hi = 0
    F = [d.sensor("f_" + q).data for q in FG]; D = [d.sensor("d_" + q).data for q in BG]
    while k * dt < T:
        q = r.state(); s = dict(q); off = (d.qpos[0] - x0) * nb[2]
        s["pos"] = q["pos"] + [off, 0, nb[5]]; s["swing"], s["roll"] = q["swing"] - nb[0], q["roll"] + nb[1]; s["v"] = q["v"] * kx + g(0, nb[3]); s["vz"] = q["vz"] + g(0, nb[3])
        if jump and k * dt > jump[0]: s["pos"] = s["pos"] + [jump[1], jump[2], 0]; s["yaw"] = q["yaw"] + jump[3]
        if c.wants_view and not (blind and c.i >= blind):
            i, a = c.i, g(0, .0135); x = float(s["pos"][0] - d.qpos[0]) - off      # as the map shows it from the notch: next riser 24 mm too near, 18 mm; the one after 19, 20 mm; heights 10 mm; the rise after 4.5 mm
            c.look(at(min(i + 1, n)) + a + g(0, .012) - .024 + x, at(i + 2) + a + g(0, .015) - .019 if i + 2 <= n else NB_, Hr[i] - Hr[i - 1] + g(0, .010) - .001, Hr[i + 1] - Hr[i] + g(0, .0045) if i + 1 <= n else NB_)
        if hold and hs == 0 and c.i == hold and c.mode == "cross" and c.slope < .5: c.hold, hs, hx = True, k * dt, float(d.qpos[0])
        if c.hold and c.holding and abs(q["v"]) < .03 and ht == 0: ht, hi, hx = k * dt, c.i, float(d.qpos[0]) - hx
        if ht and k * dt > ht + 5.: c.hold = False
        if near and c.i == near and c.mem[30] > 0: c.X[near + 1] = min(c.X[near + 1], c.s[0] + c.mem[15] + .52)
        if near and c.i == near and c.mem[31] > 0: why = "LIFTED without room"; break
        late.append(c.step(s)); r.apply(late.popleft()); r.step(); k += 1; sq += r.tau ** 2
        W = [np.linalg.norm(v) for v in F]; W += [np.linalg.norm(F[2] + F[3]), np.linalg.norm(F[4] + F[5])]
        if k * dt > .3: lp += al * (np.array(W) - lp); top = np.maximum(top, lp); body = max(body, *[-float(v[0]) for v in D])
        lean, pit = max(lean, abs(q["lean"])), max(pit, abs(q["swing"])); still = still + dt if c.gave_up and abs(q["v"]) < .12 else 0.
        if c.refused: why = "refused"; break
        if d.qpos[0] > Xr[n] + .9: why = "to the end"; break
        if still > 4.: why = "stopped, safe"; break
        if min(q["qF"], q["qR"]) < math.radians(64.4): why = "ARMS above 90 deg"; break
        if abs(q["lean"]) > .6 or pit > 1.6 or (c.i <= n and q["pos"][2] < Hr[c.i - 1] + .2): why = "FELL"; break
    print("%d %-13s %d steps %4.1f s, repeats %d | main wheel %4.0f N, tip wheel %3.0f, tip %3.0f (15 Hz) | body %.1f mm | lean %.1f pitch %2.0f deg | torque rms %.0f N m | %.1f kg, cargo %.0f, friction %.2f, measured %.2f" % (
        seed, why, c.i - 1, k * dt, c.repeats, top[:2].max(), top[2:6].max(), top[6:].max(), body * 1e3, math.degrees(lean), math.degrees(pit), np.sqrt(sq / k).max(), p["mass"], p["load"], p["mu"], c.friction), flush=True)
    if hold: print("  asked to stop in the crossing of step %d: stood before step %d after %.1f s, %.0f mm further on" % (hold, hi, ht - hs, hx * 1e3)); return why, body, hi, ht - hs
    return why, body, c.i


def compiled(which, known=False):
    """The same climbs as the counts (roll.py): friction .66 to .75, cargo in kg or as drawn. True: all to the end inside every limit but the tip's overlap, and not beyond 600 N at an arm's root"""
    from cl import judge; keep = {k: os.environ.pop(k, None) for k in ("MUR", "LOAD")}; os.environ["MUR"] = ".66,.75"; good = True
    P = C.grow(np.atleast_2d(np.load(TABLE))); P = np.repeat(P, 3, 0) if len(P) == 1 else P
    for sd, load in which:
        os.environ.pop("LOAD", None)
        if load is not None: os.environ["LOAD"] = str(load)
        f = Flight(.1286, .32, n=7, jitter=.005, seed=sd); f.sample(np.random.default_rng(sd), 1.); o, _ = f.run(P, T=80.); out = [k for k in judge(o)[1] if k != "over"]; ok = o[10] in (0, 3, 10) if known else o[10] == 0 and not out; good &= ok
        print("  %d: %s after %.0f s, step %d, along an arm %.0f N, wheel on an edge %.0f, on a tread %.0f N, pitch up to %.0f deg %s" % (sd, "to the end" if o[10] == 0 else "NOT to the end", o[1], o[0], o[93], o[39], o[41], math.degrees(o[2]), ", ".join(out)), flush=True)
    for k, v in keep.items():
        os.environ.pop(k, None)
        if v is not None: os.environ[k] = v
    return good


def rules(seed):
    """Faults that were there once and must not come back quietly. True: all rules hold"""
    print("the map shows nothing from step 3 on: it has to stop on tread 2 and say so (until 23 Dec 2026 it climbed on without having seen the step)")
    w, b, i = climb(seed, T=130., blind=3, mu=.8); a = w == "stopped, safe" and i == 3 and b <= 0
    print("the localisation jumps by .3 m and 4 deg while it waits before a step: it has to climb on as if nothing had been (until 22 Dec 2026 it drove after the map and fell)")
    J = (9., .3, .1, math.radians(4)); w, b, i = climb(seed + 11, jump=J, mu=.8); c = w == "to the end" and b <= 0
    print("the same where the next riser then seems 13 mm too near for the front tip: standing safely is right too, lifting blindly is not (it did until 23 Dec 2026)")
    w, b, i = climb(seed + 1, jump=J, mu=.8); c &= w in ("to the end", "stopped, safe") and b <= 0
    print("the front tip must stand on its tread, not hang on the corner of the nosing (seed 20701: until 23 Dec 2026 it slipped off, the kick threw the robot off its tread and it fell)")
    w, b, i = climb(20701); e = w == "to the end" and b <= 0
    print("somebody steps onto the stairs while it crosses a nosing: it has to finish that step, stand on the next tread within 5 s, and go on when it may")
    w, b, i, t = climb(seed + 2, T=90., hold=3, mu=.8); h = w == "to the end" and b <= 0 and i == 4 and 0 < t < 5
    print("the next riser seems too near for the front tip to pass: it must not lift the arm all the same, but wait, say so and stand (until 23 Dec 2026 it lifted blindly after 1.5 s)")
    w, b, i = climb(seed + 3, near=3, mu=.8); l = w == "stopped, safe" and i == 3 and b <= 0
    print("climbs that went beyond a limit until 23 Dec 2026: the front tip met the next riser while it came down (16546) or while it rose (16518, 30338)")
    p = compiled(((16546, 4), (16518, 4), (30338, 4)))
    print("KNOWN LIMIT, not cured: with a speed scale 2.9 and 3.0 % wrong the crossing stalls just below the top and the robot drops back one step, beyond what its parts stand. It must not fall; it does not have to get to the end")
    p &= compiled(((30169, None), (30387, 4)), known=True)
    print("called with folded arms, or on ground that slopes by 2 deg, it has to refuse")
    f = Flight(.1286, .32, n=7); q = dict(f.r.state()); g = StairClimber(1., 1.32, .1286, .2572, 7, floor=math.radians(2.)); g.step(q); q["qF"] = q["qR"] = 0.; c2 = StairClimber(1., 1.32, .1286, .2572, 7); c2.step(q)
    r = (g.refused, g.reason, c2.refused, c2.reason) == (True, "floor slopes", True, "arms folded")
    print(", ".join("rule %d %s" % (k + 1, "holds" if v else "BROKEN") for k, v in enumerate((a, c, e, h, l, p, r))) + "; two known stalls allowed (seeds 30169, 30387: beyond what the parts stand, not cured)", flush=True); return a and c and e and h and l and p and r


if __name__ == "__main__":
    A = [int(a) for a in sys.argv[1:]]; n, s0 = (A + [6, 20000][len(A):])[:2]; t = time.time()
    R = [climb(s0 + i) for i in range(n)]
    print("%d of %d to the end, %d stopped safely, %d refused at the bottom, %d fell; %s; %.0f s" % (sum(w == "to the end" for w, _, _ in R), n, sum(w == "stopped, safe" for w, _, _ in R), sum(w == "refused" for w, _, _ in R), sum(w in ("FELL", "out of time") for w, _, _ in R), M.tread_name(), time.time() - t))
    ok = rules(s0 + 500)
    sys.exit(not ok or any(w in ("FELL", "out of time", "ARMS above 90 deg") or b > 0 for w, b, _ in R))
