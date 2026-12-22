# Stairs (mk3/stairs): climbing step by step, full MuJoCo

## Now
22 Dec 2026, 20:35 UTC. All numbers are simulation, 7 steps of 128.6 x 320 mm, robot 35.3 kg + 0/2/4 kg cargo that the controller does not know, mast up, friction .6 to .9.
- Up, TUNING seeds, errors of the real map, tyre law 2.4: 46 of 46 climbs to the end, 43 of them inside every limit; about 30 s per climb (last small change since then: 8 of 8, 7 inside).
- A crossing given up on purpose, 4 kg, friction .6: 45 of 45 roll back to their tread. Camera reading fails from step 3 on: 5 of 5 stop safely.
- Not proven yet: the proof on fresh seeds (100 + 30 + 30) has not run.
- Friction .45: 4 of 10 get up, 5 stop safely, 1 falls back. Friction .35: falls back in 2 of 5. So a friction test must come before step 1 (not written yet).
- Down: tail first 8 of 10 to the end, 1 of 10 inside the limits. Not usable. Nose first never works.
- Running: tuning tables for the soft and the stiff end of the tyre law.
- Next: freeze, proof up, friction test before the first step, then the way down.
- Blocked by: nothing.
- Go on with: `cd mk3/stairs && TREAD=best python3 cl.py up 128.6 320 tables/cma1.npy 30 12100` (tuning seeds; 13000 and above are kept for the proof: do not look at them)

## What the next owner must know
**Try it.** `python3 mk3/stairs/test_stairs.py 2` (1 to 2 minutes): two whole climbs with sim/model.py's own robot, stepped one by one; exit code 0 = none fell. `cl.py` runs the same climbs compiled
(2 s each) and judges every limit: VALID = to the end and inside all, ok = to the end, BAD = not. Environment: TREAD=low|best|high (spread of the tyre law), J processes, MU, LOAD, SEEDS=1,2,3, BLIND=3
(no camera from step 3 on), BIAS=0 (map without its mean error), MAST=0, SUB=2 (half time step), SAVE=file.npy.

**Idea.** On every tread the robot stands still in the notch: tyres against the riser, front tip on the tread after the next, rear tip one tread back (mode 0). Then it crosses one nosing in one go (mode 1). The
references are functions of the wheel's contact angle on the nosing, not of time. Near the top (from about 25 deg) no arm can carry: it needs the speed it has then. A crossing that fails rolls back
into the notch and is repeated, faster; after two failures the robot stays there on both arms and says so (`gave_up`).

**Files.** `stairs.py` interface `StairClimber` (head of the file = manual). `ctl.py` climber, with `first`, `look`, `felt`: what it learns of the flight. `ctlb.py` way back and way down tail first. `ctld.py` down nose
first (given up). `fast.py` MuJoCo stepped from compiled code; `roll.py` one climb with all errors and loads. `plan.py`, `opt3.py` planar twin and training (CMA-ES). `tables/cma1.npy` up, `back.npy` way back and down;
`mkpar.py up=tables/cma1.npy back=tables/back.npy` writes `params.json`, which stairs.py reads. `dbg/`: `tr.py` trace, `cont.py` where the largest overlap is, `fault.py` faults on purpose, `retreat.py` crossings
given up on purpose, `same.py` compiled against model.py (difference 0), `see1.py`, `see2.py` what the camera and the map show from the notch.

**Map errors** (from ONE climb with 20 looks, replayed through the simulated sensors by the autonomy): next riser -24 +-18 mm (too near), the one after -19 +-20, height -1 +-10, rise between the next two treads
0 +-4.5, drawn anew at every step, normal distribution, not cut off. A second climb of our own gave -20 +-16 and -18 +-21. The climber feels every riser with its wheels and learns the mean error itself; no constant is
added, so the mean may be taken out of the map at any time (both ways tested). Very dark or glossy steps: untested. Open risers: not climbed.

**Limits.** Main wheel on an edge 600 N repeated, 820 N once (540 until 22 Dec, 14 h UTC); on flat tread 1,440 N repeated (cl.py judged with 1,148 until 22 Dec, 20:30 UTC; set right on the wheel's calculation, `cad/README.md`);
tip 515 N, one tip wheel 383 N, sideways 80 N (15 Hz); body, arms and mast must not touch; overlap of a tip by its load formula + .15 mm.

**Known.** A 340 mm tread is out of reach (the front tip needs 598 mm, has 583). numba's cache does not notice environment variables inside ctl.py: change constants in the file. Seeds already looked at, not for a
proof: 700-719, 7000-12009, 20000-30003. What is outside a limit now and then: the front tip touches the next riser or lands at about 1 m/s (overlap .2 to .5 mm beyond its formula, about 1 climb in 15).
