# Stairs (mk3/stairs): climbing step by step, full MuJoCo

## Now
22 Dec 2026, 21:52 UTC. All numbers are simulation: 7 steps of 128.6 x 320 mm, robot 35.3 kg + 0/2/4 kg cargo that the controller does not know, mast up, friction .6 to .9, errors of the real map, tyre law 2.4, masses "cad 22 Dec 35.23".
- Up, TUNING seeds: 104 of 105 climbs to the end, 98 inside every limit, 1 safe stop, none rolled back; 1 more refused at the bottom. About 34 s per climb. 32 repeats with today's masses: 32 to the end, 31 inside every limit.
- Friction test on the ground before the first step (`grip.py`, 1 s, own signals only): error +.02 +-.025; measured below .60 = it does not climb.
- Without that refusal: friction .55 to .60: 33 of 40 to the end, none rolled back; .50 to .55: 24 of 40, 1 rolled back; .45 to .50: 11 of 40, at least 2 rolled back.
- A robot that rolls back over the edge behind is caught on a tread below (1 to 3 treads, body never touched, but up to 1.5 kN on a tip: inspect the arm). That counts as a failure.
- Down: tail first 8 of 10 to the end, 1 of 10 inside the limits. Not usable. Nose first never works.
- Running: the PROOF (next section). Then: the way down, tail first.
- Open with the arm: force along it at its root, 100 Hz, up to 643 N at a landing (it is calculated for 515); bending 89 N m (120).
- Go on with: `bash mk3/stairs/proof.sh /tmp/proof 4 14000` (the same proof on other seeds, 4 processes, about 20 minutes)

## Proof of the way up, written down BEFORE the start
Commit: d571fa5a321ecc3d41915e32e377bf397ce592d0, written here 22 Dec 21:52 UTC, before the start (code from an export of it, nothing changed in between). Command: `bash proof.sh <folder> 1 13000`. Every block counts apart: to the end, inside every limit, refused at the bottom, safe stop on the stairs, rolled back.
| block | seeds | climbs | pass mark |
|---|---|---|---|
| A friction .3 to 1.0, middle of the tyre law: test of the refusal | 13160 to 13189 | 30 | nobody rolled back, not even when caught |
| B1 friction .6 to .9, middle of the tyre law | 13000 to 13099 | 100 | at least 98 to the end, at least 90 inside every limit, no fall that touches the body |
| B2 soft end of the tyre law | 13100 to 13129 | 30 | no mark agreed, reported as it is |
| B3 stiff end of the tyre law | 13130 to 13159 | 30 | no mark agreed, reported as it is |
| C1 stopped on tread 2, held | 13190 to 13194 | 5 | stays 60 s |
| C2 the same, motors off | 13195 to 13199 | 5 | stays 60 s; if not, it goes into the rules for use |

A robot refused at the bottom counts in B as NOT to the end. "Inside every limit" is `LIM` in cl.py (see Limits below). The force and the moment at the arm's root are recorded, but are not a limit of this proof.

## What the next owner must know
**Try it.** `python3 mk3/stairs/test_stairs.py 2` (1 to 2 minutes): two whole climbs with sim/model.py's own robot, stepped one by one; exit code 0 = none fell. `cl.py` runs the same climbs compiled
(2 s each) and judges every limit: VALID = to the end and inside all, ok = to the end, BAD = not. Environment: TREAD=low|best|high (spread of the tyre law), J processes, MU, LOAD, SEEDS=1,2,3, BLIND=3
(no camera from step 3 on), BIAS=0 (map without its mean error), MAST=0, SUB=2 (half time step), SAVE=file.npy.

**Idea.** On every tread the robot stands still in the notch: tyres against the riser, front tip on the tread after the next, rear tip one tread back (mode 0). Then it crosses one nosing in one go (mode 1). The
references are functions of the wheel's contact angle on the nosing, not of time. Near the top (from about 25 deg) no arm can carry: it needs the speed it has then. A crossing that fails rolls back
into the notch and is repeated, faster; after two failures the robot stays there on both arms and says so (`gave_up`).

**Files.** `stairs.py` interface `StairClimber` (head of the file = manual). `grip.py` friction test. `proof.sh` the whole proof. `ctl.py` climber, with `first`, `look`, `felt`: what it learns of the flight. `ctlb.py` way back and way down tail first. `ctld.py` down nose
first (given up). `fast.py` MuJoCo stepped from compiled code; `roll.py` one climb with all errors and loads. `plan.py`, `opt3.py` planar twin and training (CMA-ES). `tables/cma1.npy` up, `back.npy` way back and down;
`mkpar.py up=tables/cma1.npy back=tables/back.npy` writes `params.json`, which stairs.py reads. `dbg/`: `tr.py` trace, `cont.py` where the largest overlap is, `fault.py` faults on purpose, `retreat.py` crossings
given up on purpose, `same.py` compiled against model.py (difference 0), `stay.py` stopped on a tread, motors held or off, `gr1.py` the friction test alone, `tips.py` where the largest tip loads are, `see1.py`, `see2.py` what the camera and the map show from the notch.

**Map errors** (from ONE climb with 20 looks, replayed through the simulated sensors by the autonomy): next riser -24 +-18 mm (too near), the one after -19 +-20, height -1 +-10, rise between the next two treads
0 +-4.5, drawn anew at every step, normal distribution, not cut off. A second climb of our own gave -20 +-16 and -18 +-21. The climber feels every riser with its wheels and learns the mean error itself; no constant is
added, so the mean may be taken out of the map at any time (both ways tested). Very dark or glossy steps: untested. Open risers: not climbed.

**Friction.** The test measures the ground under the tyres before the stairs. A wet or polished tread higher up cannot be seen from below. The robot then usually stops safely, but may roll back.

**Limits.** Main wheel on an edge 600 N repeated, 820 N once (540 until 22 Dec, 14 h UTC); on flat tread 1,440 N repeated (cl.py judged with 1,148 until 22 Dec, 20:30 UTC; set right on the wheel's calculation, `cad/README.md`);
tip 515 N, one tip wheel 383 N, sideways 80 N (15 Hz); body, arms and mast must not touch; overlap of a tip by its load formula + .15 mm.

**Known.** A 340 mm tread is out of reach (the front tip needs 598 mm, has 583). numba's cache does not notice environment variables inside ctl.py: change constants in the file. Seeds already looked at, not for a
proof: 700-719, 7000-12399, 20000-30010. What is outside a limit now and then: the front tip touches the next riser or lands at about 1 m/s (overlap .2 to .9 mm beyond its formula, 7 of 105 climbs).
