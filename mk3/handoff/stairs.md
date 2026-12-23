# Stairs (mk3/stairs): climbing step by step, full MuJoCo

## Now
23 Dec 2026, 09:15 UTC.
- **NO VALID COUNT OF CLIMBS EXISTS AT THE MOMENT.** A bug in the fast loop (`roll.py`, used by `cl.py`, `proof.sh`, `dbg/hold.py`) put the body's centre of mass back to its nominal height before the first step: the cargo's weight was simulated, but not its place (140 mm below the axle), and the random height was lost. Seed 20001, 4 kg: whole robot 22 mm below the axle instead of 41.
- It is in every number since 22 Dec 19:40 UTC: the first proof (~~97 of 100 to the end, 88 inside~~, seeds 13000 to 13199), the rehearsals, "3 bad climbs in 400 at .66 to .75", and in this file the tables under "Friction", "Go / no-go", "Stop" and "Arms". They stay as what was measured with the wrong robot. The files in `mk3/stairs/` still have the bug.
- Cured 23 Dec 08:57 UTC in `stairs/next/roll.py`. New there: `Flight.check()` reads everything a seed draws back from the model before the first step of every climb (mass, centre of mass, inertia, friction, treads, risers, nosing, tyre law, start) and stops with an error; `test_stairs.py` calls it too.
- `test_stairs.py` steps `sim/model.py` directly and never had the bug: that is how it came out. It ends with exit code 1 now: the friction test reads .06 to .14 too low with the right centre of mass and has to be calibrated again.
- In work: (a) the first proof, corrected: same code, same seeds, only this cure. (b) friction test, calibrated over 0 to 4 kg and all heights of the centre of mass. (c) the 400 climbs at .66 to .75 and the 60 stops again, then `python3 mk3/stairs/next/test_stairs.py`, then the rehearsal: `bash mk3/stairs/next/proof.sh /tmp/reh 1 18500` (about 330 climbs; ends with every mark as MET or MISSED).
- The second proof needs: that rehearsal met, `next/` copied to `mk3/stairs/` and committed, commit written into this file, then `bash mk3/stairs/proof.sh <folder> 1 14000` from an export of the commit. Seeds 14000 to 14829 and 18500 to 19329: nobody has looked at them.
- Setting of all numbers: simulation, 7 steps of 128.6 x 320 mm, robot 35.3 kg + 0/2/4 kg cargo that the controller does not know, mast up, errors of the real map, tyre law 2.4, masses "cad 22 Dec 35.52".
- New in the code since the first proof: friction test before step 1 ("Friction"), start .8 to 1.0 m before the first riser, `hold` for a person and the contract with the autonomy ("Stop"), folded arms refused ("Arms"). Go / no-go: tried and dropped.
- Down: tail first 8 of 10 to the end, 1 of 10 inside the limits (older code). Not usable. Nose first never works.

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

**NOT VALID (found 23 Dec 08:57 UTC): these climbs ran without the random height of the centre of mass and without the cargo's place, against what is written above. See "Now". The table stays as what was measured.**
**Result** (22:00 to 22:09 UTC, every climb in `mk3/stairs/proof/13000.txt`):
| block | to the end | inside every limit | refused at the bottom | safe stop | rolled back | mark |
|---|---|---|---|---|---|---|
| A 30 | 16 | 16 | 14 (true friction .30 to .55) | 0 | 0 | passed |
| B1 100 | 97 | 88 | 2 | 1 (before step 1) | 0 | **missed: 98 and 90** |
| B2 30 | 29 | 29 | 0 | 1, a hard one | 0 | - |
| B3 30 | 30 | 29 | 0 | 0 | 0 | - |
| C1 5 held | 4 stopped, 4 stayed | | 1 | | 0 | stays |
| C2 5 motors off | 5 stopped, 5 stayed | | 0 | | 0 | stays |

Outside a limit in B1, 9 climbs: overlap of a tip .15 to .33 mm beyond its formula (8), one tip wheel 411 N (1; 383 allowed). In B3 one: sideways 80 N, on the limit. The hard stop in B2 (seed 13113): it turned back at 80 % of step 3 and dropped into the notch below: tip wheel 817 N, tread 1,782 N (1,440 repeated, 2,180 once), body not touched. It ended standing, but the arm would have to be inspected.
Seeds 13000 to 13199 are used up now.

## Second proof: marks, fixed 22 Dec 22:12 UTC by the coordinator, before any result
Same blocks, new code (the commit is written here before the start). Seeds: see 7, which replaces 14000 to 14199.
1. B1, inside every limit: at least 90 of 100. Stricter than before: the force along the arm at its root, 100 Hz, at most 515 N, now belongs to the limits. Reason: the first proof showed up to 1,107 N there.
2. B1, to the end: refusals are counted apart. At most 5 of 100 refused, and of the climbs BEGUN at most 2 not to the end. Reason: the old mark is older than the friction test; with true friction from .60 on and the scatter of the test (.025), 1 to 3 refusals in 100 are to be expected, and a refusal near the limit is right. Giving up before step 1 without a reason counts as not to the end. The first proof would have missed under these marks too.
3. A: nobody rolled back. A, B1, C: no HARD stop (it stands, but a part went beyond its limit and has to be inspected; column of its own).
4. B2, B3: at least 27 of 30 inside every limit.
5. Added 22 Dec 23:46 UTC, from the wheel agent's calculation of short blows, before any value of a tip at 100 Hz had been looked at. The same marks hold for control. They belong to "inside every limit".
   - Along the arm at its root, 100 Hz: front 600 N, rear 570 N, never above (replaces the 515 N of mark 1, which stays the target).
   - 15 Hz, lasting: 80 N sideways, 300 N across the arm in its plane. The whole load of the rear tip counts as on one of its wheels (383 N): the real omni-wheels have gaps.
   - 100 Hz, "again and again", passed at most ONCE in a climb: sideways 260 N at the tip or 95 N m at the root; in the plane 350 N (480 N while the motor holds with 60 N m or less); inner wheel: side / 260 + (along and in-plane) / 570 = 1.
   - 100 Hz, "never": sideways 520 N or 190 N m; in the plane 420 N (570 N while the motor holds with 60 N m or less).
   - How it is counted: all of these blows of both arms together, one count each time any of them passes its line (ended when it is back below .7 of it); more than one in a climb is outside. "Along and in-plane" is the resultant of the two. Inner wheel: its own share at the front, the whole tip at the rear.
   - Seen before these marks were set: only the sideways moment at the arm's root at 100 Hz, printed by cl.py as the worst of each batch since the first proof: 19 to 67 N m, batches with failed climbs included. No tip load at 100 Hz.
6. BLOCK D, added 23 Dec 00:27 UTC by the coordinator, before any such climb was run. 20 climbs in the usual mixture (B1), seeds 14200 to 14219, while the localisation is wrong: ONE jump of the pose at a random moment between 0 and 30 s (friction test and waiting included), .05 to .5 m in any direction of the plane, up to 5 deg, all evenly drawn; and all the time a slow creeping of .1 m in 10 s, direction drawn once per climb. For 2 s after the jump the map still shows the stairs where they were before it (my assumption, autonomy has not given a figure).
   - Marks: 0 falls, nobody rolled back, no HARD stop; at least 17 of 20 to the end and inside every limit, the rest stops safely (a refusal at the bottom counts as the rest).
   - Reason: up to 22 Dec the climber followed the pose of the map. With a jump of .2 m or more while it waited in a notch 6 of 6 fell or turned over, with .05 m 1 of 2. The first proof had no jump in it.
7. CHANGED 23 Dec 01:50 UTC by the coordinator, AFTER three rehearsals (seeds 15100 to 15919) and before any climb of the proof. Two facts belong to it:
   - **The refusal mark in 2 (at most 5 of 100 refused in B1) is dropped,** because the lowest friction the robot climbs at goes up from .60 to .66 and it will refuse about 20 of 100 in the usual mixture (friction .6 to .9). The old mark cannot be met any more; that is why it is changed.
   - **Why the limit goes up:** ~~all 6 bad climbs of the three rehearsals and of two blocks on slippery ground had a TRUE friction below .68: 6 of 227 below, 0 of 376 above~~ (01:50 UTC). Struck as a proof on 23 Dec, 04:35 UTC; it stays here as what it was: a line drawn after seeing the data. What came after it, all at a TRUE friction of .66 to .75:
     - seeds 16300 to 16499, 200 climbs begun (04:20 UTC): seed 16448 (4 kg, friction .73) fell sideways.
     - seeds 30100 to 30410, 200 climbs begun, half of them with 4 kg (05:45 UTC): 198 to the end, 194 inside every limit, 2 HARD stops, 30169 (.70, 2 kg) and 30387 (.69, 4 kg), tips up to 942 N. Nobody fell or rolled back over an edge.
     - **So 3 bad climbs in 400 at .66 to .75, between about 1 in 50 and 1 in 600 (95 %).** *[wrong centre of mass, see "Now": to be measured again]* That is the robot's property as it is built and driven now. It belongs beside the result of the proof, whatever that says: 100 climbs can well show none.
   - New instead: of the stairs with TRUE friction from .75 on at most 3 % are refused. All refusals are counted and shown by true friction (below .66, .66 to .70, .70 to .75, above). At most 2 climbs in the whole proof are begun below .60 true friction.
   - Seeds: drawn upward until 100 climbs are BEGUN in B1 and 30 each in B2 and B3, 20 in D (in D a refusal is no longer counted as "the rest", the next seed is drawn). No seed is left out, none is used twice. Ranges, so that no block runs into another: B1 from 14000, B2 from 14400, B3 from 14500, A 14600 to 14629, C from 14650, D from 14700.
   - Everything else stays: 90 of 100 and 27 of 30 inside, of 100 begun at most 2 not to the end, 0 HARD stops in A, B1, C and D, nobody rolled back in A and D, 0 falls in D.
   - What the proof then means: "climbs from a measured grip of .66 on: dry stone, concrete, wood; not wet polished stone".
8. BLOCKS C3 AND C4, a stop for a person, decided 23 Dec 07:52 UTC by the coordinator, before the rehearsal (seeds from 18500) and before any climb of the proof, but knowing the 100 climbs of the table under "Stop" (seeds 15206 to 15289 and 30300 to 30339). 40 climbs begun together: C3 20, asked at any moment of the climb after the friction test; C4 20, asked in the middle of a crossing, step 1 to 7. Hold 10 s, then it may go on.
   - 0 falls, 0 HARD stops, nobody rolled back by a step or more.
   - Whoever is asked stands within 8 s and has gone at most .37 m along the stairs (one step and 5 cm), or is on the landing. The landing is allowed on the last step only and counted in a line of its own, with the way.
   - At least 39 of 40 to the end after they may go on.
   - At most 2 of 40 outside a repeated limit; 0 above a line that must never be passed, at 15 and at 100 Hz (short blows as in 5, along an arm at its root 600 / 570 N, main wheel 820 N on an edge, 2,180 N on a flat tread).
   - If the proof meets everything but these: it is no part-success. Climbing near people is then closed, climbing with nobody in sight open, and it is written like that.
   - Seeds: C3 from 14740, C4 from 14780, upward until 20 have begun.
If it misses too, there is no third try on the same way: then the success rate is stated as it is.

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

**Place: its own count, never the map's pose.** The pose given to `StairClimber.step` is used once, at the start. Then the climber counts its own way from wheel speed, inertia and gyro (`ctl.reckon`). Readings of the map (`look`) must
be in the same frame and belong to the same pose as the last `step`: only the distance from the robot counts; a reading more than 8 cm off what it has felt is ignored. Reason: until 22 Dec it followed the pose. A correction of
the localisation by .2 m or more while it waited in a notch made 6 of 6 fall or turn over, .05 m 1 of 2; with the count nothing moves. If the map itself is older than the jump, .2 and .5 m end in a safe stop, .05 m and 5 deg go on.
`dbg/jump.py` shows it, `test_stairs.py` ends with a test of it and of the rule "never on without having seen the next step" (both fail on the old lines).

**The way back near the top, a limit of the robot.** From below 26 deg of contact angle a crossing must not fail; if it does, the robot arrives at the bottom of the step damaged. Measured on 22 Dec with failures made on purpose at 26 deg:
40 climbs, each with one or more ways back, 0 to 12 of 40 inside the limits in six variants of the controller, 2 to 7 HARD stops, 1 to 8 rolled back further than one step, 0 to 4 fell sideways; an arm at its root up to 2,045 N, a tread up to 2,680 N (10 climbs before).
None of the six was clearly better, so none is in. Standing there and calling for help is not possible: between about 8 and 22 deg neither tip reaches a tread that carries it, and from 22 deg on the robot comes down with about .5 m/s,
more than the friction of the tyres on the nosing (.6 to .8) can stop before the notch. Without failures on purpose it is rare: of 356 climbs begun in the two rehearsals of 22 Dec, 18 had a way back from any angle; 1 of them ended in a HARD stop, 1 in a blow at the line "never", 3 gave up safely.

**Over the top (tried 23 Dec, taken out again).** The rule "no going back in the last 20 deg" is NOT in the code. Compared with the old way back on 200 climbs at .66 to .75 it was no better.
**Why 16448 fell, and the two HARD stops too.** When the rear arm lifts (contact angle about 27 deg) the robot had only .67 to .74 of the speed it needs (usual: .91), and the nose was already turning up at 1.3 to 2 rad/s. The nose rises to 70 deg, the drive has to let go, it stalls 3 to 12 deg below the top. There no arm reaches a tread.
It comes back at .35 to .5 m/s, falls the last 30 mm into the notch, and in 16448 bounced twice and went over the edge behind. No way back cured it: 120 climbs each, made to turn back near the top (seeds 16300 to 16499):
| way back | to the end | inside every limit | rolled back over an edge | fell |
|---|---|---|---|---|
| as it is | 100 | 56 | 12 | 1 |
| comes down more slowly | 97 | 68 | 16 | 1 |
| both arms brace, 150 N m/rad | 53 | - | 60 | 55 |
| both arms brace, and more slowly (two versions) | 55, 52 | - | 58, 61 | 37, 31 |

**Go / no-go at the lift of the rear arm (tried 23 Dec, not kept).** *[wrong centre of mass, see "Now": to be measured again]* Idea: too slow, with the nose turning up, at the last moment before the arm lifts: keep both arms down, back into the notch, new run. On the crossings it was chosen on (2,339, 6 of them turned back) the best rule caught 4 of 6 and stopped .3 % of the good ones.
What a false stop costs, forced once in 46 good climbs at a random step: 46 of 46 to the end, no HARD stop, no fall, but only 21 of 46 inside every limit (7 beyond a "never" line, body touched up to 2.5 mm in 7).
With 6 to 10 crossings a climb that costs more than the 1 climb in 100 it can save. Held-out crossings (the bad climbs of the older rehearsals) were not opened; they are still free for another idea.

**Stop, when somebody steps onto the stairs.** *[wrong centre of mass, see "Now": to be measured again]* `StairClimber.hold = True` (new, 23 Dec). It never stops in the middle of a crossing: it finishes the step, stands in the next notch on both arms (`holding`), goes on when hold is False.
| asked (seeds 15206 to 15240 and 15250 to 15289, code of 23 Dec 08:30 UTC) | climbs | to the end | inside every limit | stands after | moves on |
|---|---|---|---|---|---|
| in the last 20 deg of a crossing | 8 | 8 | 8 | 2.6 s, most 4.2 | .15 m, most .18 |
| anywhere else in a crossing | 27 | 27 | 27 | 2.8 s, most 5.1 | .24 m, most .32, and one step up |
| in a notch | 20 | 20 | 19 (15288: an arm above 600 N along, tip wheel 434 N) | 1.4 s, most 2.3 | most .06 m |
| on the ground before the first riser | 5 | 5 | 5 | 1.7 s, most 1.9 | most .18 m (.25 in 15 more trials) |

- The code before it (start nearer, on the ground it stopped only at the riser): 100 climbs, 100 to the end, 99 inside; 20 of 20 in the last 20 deg; most 6.9 s and .32 m.
- In the crossing of the last step it does not stop but rolls onto the landing, about 1.0 to 1.1 m from the question (3 of 35, before 11 of 70).
- **How long it can stand: tried for 10 min in five climbs (steps 2, 3, 4, 6 and on the ground), then to the end, 4 of 5 inside every limit.** It creeps .2 to .4 mm in a notch. The four motors together give off 3 W, none carries more than 5 N m on the average (40 N m are allowed for ever): heat sets no limit. The battery does:
  1,404 Wh (`cad/README.md`) at about 60 W for computer, lidar and network (an estimate, not measured) are some 20 h from full. Longer than 10 min has not been tried.
- A long stop used to be a trap: the robot counts its heading itself, and the gyro's zero (.02 deg/s) turned that by 12 deg in 10 min. It stood well and fell sideways when it went on (seed 15206). Since 23 Dec 08:27 UTC nothing is counted while it rests (`ctl.rests`).
- The stop tests C1 and C2 of the proof never hit a bad moment: they stop at rest in a notch, because the camera shows nothing. New blocks for that: C3 (any moment of the climb) and C4 (in the middle of a crossing), 20 climbs each, `dbg/hold.py`.

**CONTRACT WITH THE AUTONOMY: people near stairs** (set by the coordinator, 23 Dec 07:52 UTC)
1. No climb begins while anybody is on the stairs, on the first 1.5 m of the landing, or within 3 m of the foot of the stairs.
2. Somebody comes during a climb: `hold = True`, until nobody is on the stairs or nearer than 1 m. The robot then stands within 8 s and .37 m along the stairs. Asked on the last step it rolls onto the landing instead: that is why the landing has to be free.
3. In the notch it is something that people walk round. It can stand there for hours (see above); 10 min is what has been tried. Whether somebody is called before that is for the autonomy to decide.
4. Start: axle .8 to 1.0 m before the first riser, square to it (+-.1 m sideways, +-5 deg), arms unfolded, .8 m free ahead of and behind the axle, ground flatter than 1 deg.
5. This holds only if blocks C3 and C4 of the proof meet their marks. If they do not, the robot climbs only with nobody in sight.

**Friction.** *[wrong centre of mass, see "Now": to be measured again]* `grip.py`, before step 1, about 3 s (at most 8): arms spread like wings, eleven pulses of .1 s, wheels slipping, friction from the acceleration (.55) and from the torque (.45). It climbs from a measured .66 on: dry stone, concrete, wood; not wet polished stone.
| ground, 200 tests each (seeds 19400 to 19999, 0/2/4 kg; measured again 23 Dec 08:12 UTC with the new start, below) | mean error by cargo | spread by cargo | moves at most | nose at most | refused from .75 on |
|---|---|---|---|---|---|
| level | .001 .001 .005 | .023 .020 .021 | .11 m | 37 deg | 0 of 80 |
| up to 1 deg | .005 -.007 .003 | .028 .029 .022 | .16 m | 55 deg | 0 of 85 |
| up to 1 deg, rough up to .5 mm | -.007 .001 .010 | .046 .044 .036 | .16 m | 65 deg | 4 of 90 |
| 1 to 2 deg, rough (100 tests, seeds from 18160, older code) | - | up to .044 | .22 m | - | - |

Marks of 23 Dec: moves less than .10 m, spread below .035, mean errors 0 to 4 kg less than .02 apart. Missed by a little below 1 deg (the spread on rough ground, the way in 14 of 600 tests). The coordinator accepted that openly on 23 Dec for a spread up to .040; on rough ground it is .046 in this set, one robot in 52 below .60 was let through there.
Above 1 deg it is not good enough: the ground's slope comes from the map (`floor=`), above 1 deg "not measured, not climbed". It measures the ground in FRONT of the stairs. If the steps are of another material or wet, it does not know.
- **Loads of the test** (it comes before every climb, so the repeated limits count: 383 N along, 260 N sideways at 100 Hz, 90 N sideways at 15 Hz): most in these 600 tests 183, 61 and 20 N, 2.5 s of standing after a refusal included.
- **Start: the axle .8 to 1.0 m before the first riser,** changed 23 Dec 08:10 UTC from .62 to .82 m. From there the front tip, stretched out ahead while the body rocks, ran into the riser in 5 of 600 tests with 480 to 898 N along the arm. It reaches .75 m ahead of the axle and as far behind: keep .8 m free there (the ".3 m round itself" of before was too little).

**Arms.** *[wrong centre of mass, see "Now": to be measured again]* They never come near each other on the stairs: 329 mm of air at least (control/arms.py), tips axle to axle 680 mm (84 needed); 622 climbs replayed (seeds 13000 to 13189, 15700 to 15919, 30100 to 30410). Below 90 deg against the body they are free of each other, the mast and the bays (cad/sweep.py).
In a climb no arm goes above 72 deg. In the friction test one arm goes up to 57 deg on level ground and 88 on 1 deg (until 23 Dec 07:00 UTC up to 92). An arm above 90 deg, or tips nearer than 84 mm, is a failed climb in every count ("arms touch"). Called with folded arms `StairClimber` refuses ("arms folded"): unfold first, the front arm ahead.

**Limits.** Main wheel on an edge 600 N repeated, 820 N once (540 until 22 Dec, 14 h UTC); on flat tread 1,440 N repeated (cl.py judged with 1,148 until 22 Dec, 20:30 UTC; set right on the wheel's calculation, `cad/README.md`);
tip 515 N, one tip wheel 383 N, sideways 80 N (15 Hz); body, arms and mast must not touch; overlap of a tip by its load formula + .15 mm.

**Known.** A 340 mm tread is out of reach (the front tip needs 598 mm, has 583). numba's cache does not notice environment variables inside ctl.py: change constants in the file. Seeds already looked at, not for a
proof: 700-719, 7000-12399, 13000-13199, 15000-16219, 16300-16499 (slippery ground, for the choice of a variant), 17000-18399 and 19400-19999 (friction test only), 20000-30010, 30100-30410. What is outside a limit now and then: the front tip touches the next riser or lands at about 1 m/s (overlap .2 to .9 mm beyond its formula, 7 of 105 climbs).
