# Low-level control trials

Earlier control and load studies. See [the current results](../evidence/motion/) and [load basis](load_basis.md) before interpreting historical scores.

Everything here is simulation. RELEASED for driving: c6 = `mk3/autonomy/tools/c6` (control/, sim/, spec.py), with its original mass table. Older: c5.

## At the time of this study
**Verification branch.** The working simulation now uses `cad 6cbfab2 35.458`. Preserve the two historical snapshots. They need revalidation on the new mass table before transfer of any claim.

State 23 Dec, 15:20 UTC. Two controllers are released and frozen; nobody works on either any more. Fingerprint: `cd mk3/autonomy/tools/c7; cat control/*.py sim/*.py | md5sum`.
1. **c6** (`mk3/autonomy/tools/c6`, historical snapshot, b7a9c1faa81d): missions and all driving in the film.
2. **c7** (`mk3/autonomy/tools/c7`, 4a44454372e4): c6 + jam detection + getting up after a fall. May be used for getting up and for what a jammed wheel does; the film's getting up takes it.
   Same speeds and reaction to edges as c6. Not connected to the planner: "Interface of c7" says what the planner has to set and to read first.
3. Speeds: 0.5 m/s on ground it does not know, 0.4 over an edge both maps show, 0.40 to 0.25 where three edges or more are in sight, 2.0 only while the planner sets `ll.smooth = True`
   every tick ("floor known to be smooth"). Default off. The highest step that holds is 30 mm. No kerbs.
4. A fall ends c6's run: it lies still and reports. c7 gets up again.
5. What does not hold is under "Known limits"; it is published, not to be tuned again without a new decision.
6. `mk3/out/bench_lowlevel.json` is OLD (22 Dec, before c6). The numbers that count are the two release tables here; `release.py` makes them again.

## Known limits, for the safety page
- FRONT TIP AGAINST AN EDGE, found 23 Dec 15:30 UTC, after both releases: on slabs with edges of 20 mm the blow along the front arm passes the CAD's 600 N (100 Hz, never above, `cad/README.md`) in
  4 of 48 runs with c6 (up to 861 N) and 5 of 48 with c7 (up to 1,341 N), 0.36 km each. The bench had only looked at the 15 Hz mark (383 / 515 N). Nowhere else: 0 of the other 292 runs each, kerbs,
  bridge, falls and getting up. Not tuned, controllers unchanged. Whether the arm bears it is for the CAD to say: the simulation's contact does not give the true peak of a blow.
- Not backwards over an edge of 20 mm. Reversing off a slab's edge gave a blow of 601 N on a tip, 1.06 of "never", once in 48 slab runs of c7; c6 makes the same movement. The planner of 23 Dec
  does not keep this rule: it may reverse over a seen edge of up to 30 mm (`autonomy.md`).
- Hands away while it climbs or goes down a kerb: there c7's jam detection is silent, because the push of the kerb's edge looks like a jam.
- Somebody leaning with 50 N on the TOP of a wheel's rim tips it over sideways, 4 of 4.
- It takes about 2 s to notice somebody who holds it by the rim with 50 N, and goes up to 2.0 m meanwhile (at 1.0 m/s). A light rub (3 N m) goes unnoticed in half of the runs.
- After a fall wheels, tyres and bearings have to be looked at: a wheel gets up to 6,099 N in the bounces (its page allows 2,180 once).
- Down the flanks of the cable bridge (17 deg) and ramps of 7 to 11 deg it gets faster than told: up to 1.03 m/s where 0.5 is asked.
- It once leaned 31 deg on slabs with edges of 7 mm and did not fall (c6, one of 64 drives of autonomy: `autonomy/tools/drop.py`, seed 75, case 26). Cause not looked for.
- No kerbs: up 100 mm fails in half of the tries, down 150 mm passes "never" on a wheel.
- Stopping from 5 m/s is what it can, not what it may.

## c6, the numbers of its release
One run of every block, map as the robot makes it in the town, noisy sensors 5 ms late. "Inside": arrived and inside ALL limits (marks below). No fall, no wheel load
above "never", on the tips 4 of 48 slab runs above it along the front arm (see Known limits; found later), no contact of body or arms with anything, arms never touch each other, in any of the 340 runs.
| block | runs | arrived | inside | 15 Hz: along N | side N | edge N | flat N | 100 Hz: share of "never" |
|---|---|---|---|---|---|---|---|---|
| slabs, edges of 20 mm, seeds 1100 to 1123 and 1200 to 1223 | 48 | 48 | 41 | 377 | 82 | 778 | 1502 | 1.44 |
| edge up 30 mm | 12 | 12 | 12 | 92 | 14 | 429 | 620 | 0.38 |
| edge down 30 mm | 12 | 12 | 12 | 107 | 17 | 228 | 1048 | 0.32 |
| cable bridge, half of them with 4 kg | 12 | 10 | 10 | 141 | 51 | 409 | 1036 | 0.41 |
| smooth floor and slopes of 5 and 8 deg | 24 | 24 | 24 | 128 | 21 | 17 | 870 | 0.37 |
| stops from 0.5, 1, 2 (and twice 5) m/s, friction 0.9 and 0.5 | 38 | 36 | 36 | 136 | 31 | 0 | 620 | 0.40 |
| turns, 1 rad/s standing | 12 | 12 | 12 | 73 | 61 | 0 | 620 | 0.43 |
| turns, 2 rad/s standing | 12 | 12 | 6 | 86 | 73 | 0 | 620 | 0.61 |
| turns while driving 0.5 to 1.5 m/s | 48 | 45 | 37 | 134 | 89 | 0 | 620 | 0.62 |
| pushes of 50 N for 0.5 s, 0 / 0.5 / 1 m/s | 54 | 54 | 54 | 101 | 4 | 0 | 619 | 0.38 |
| turn on the spot on 5 and 8 deg | 12 | 9 | 9 | 72 | 62 | 0 | 619 | 0.41 |
| stand on 12 and 20 deg, across 5 | 24 | 24 | 24 | 82 | 7 | 0 | 661 | 0.28 |
| climb 12 deg and stop | 6 | 5 | 5 | 122 | 5 | 0 | 586 | 0.28 |
| climb 20 deg and stop (can, not may) | 6 | 0 | 0 | 149 | 5 | 0 | 529 | 0.32 |
| stand still 20 s, flat, 5 deg, on an edge | 20 | 20 | 20 | 67 | 26 | 577 | 999 | 0.39 |
(`cd mk3/bench/tools; python3 release.py 4 slabs 1100 out.json`, groups slabs 1200, edges+bridge 800, stops+turns+pushes+slopes+still 700, floor 1500; two rented machines, "speed" and "cad".)
Limits and missed marks, published as they are:
- Slabs with edges of 20 mm: 0.35 m/s on average (its property, see below). Two wheel loads above 600 N in 305 m of slabs, largest 778 N (820 once). In the town by the count of its
  edges: one in about 37 km.
- One hidden edge at 0.5 m/s, any angle, any height up to 30 mm: at most 703 N. At 0.6: 628 (12 mm) to 913 N (30 mm). At 0.7: 807 to 1,119 N.
- Town (two pairs of missions): slowed on 9.7 and 16.1 % of the way, without a true edge near on 7.6 and 8.0 %. A mission takes 1.3 to 2.5 times the planner's own time, 1.00 to 1.11 times
  the time at 0.5 m/s throughout.
- Missed per 100 true edges crossed (`missed.py`): 85 of 14 mm, 60 of 16, 28 of 18, 11 of 20, none of 24 and 30 mm. 0.5 m/s holds without seeing any.
- Turning at 2 rad/s (and at 1 to 1.5 rad/s while it drives 0.5 to 1.5 m/s): the tips pass "again and again" more than once in a run of 10 s in about one run of four. Better 1 rad/s.
- Turning on the spot on 5 and 8 deg: drift 11 to 17 mm, in 3 of 12 runs 23 to 25 (20 asked). Climbing 20 deg: 0.35 to 0.40 of 0.5 m/s, once in six not at all (it takes the map's noise for an edge there); may: 12 deg.
- Cable bridge with 4 kg: rolls down it at up to 1.03 m/s (1.0 asked), loads inside.
- From before, not counted again: after a fall one main wheel gets up to 3,819 N (2,180 allowed) when it gets up, therefore RISES = False. Rolls away lying folded on a slope of
  5 / 8 / 12 deg: caught in 13 of 20 / 14 of 24 / 6 of 27, because the second arm waits 0.1 s so that the arms never meet. A fall within the 0.5 s in which the arms
  come out finds them half out. Folding is refused above 2 deg. The arms move only with the mast down (`arms.order` refuses).
- It trusts the way it is given: what the planner sends it into, it drives into. It does not notice a jammed wheel or somebody leaning on its rim (c7).
- It has no limit for the height of an edge: proven up to 30 mm. Higher ones it would try with the old kerb code (below), not proven with a wrong map. The planner keeps it away
  (`GYRA_KERB_MM`, 35).
Stopping (longest of 6; friction 0.9 / 0.5): from 0.5 m/s 0.08 / 0.09 m, 1.0 0.21 / 0.26, 2.0 0.58 / 0.85; from 5 m/s 2.85 m (what it can, not what it may).

## c6 in detail
- MARKS. Tip along the arm 383 N again and again / 515 once (below 15 Hz), tip sideways 80 in front, 90 behind; below 100 Hz tip sideways 250 / 500 (260 / 520 until
  23 Dec 15:20 UTC: the actuator's bearing), along the arm never above 600 in front, 570 behind, across the arm's plane 350 / 420 (480 / 570 while the motor holds with 60 N m or less); main wheel flat
  1,440 / 2,180, on an edge 600 / 820; no contact of body or arms with anything. "Again and again" may be passed once a run, "never" not at all.
- WHY 0.5: the first wheel's blow (600 N) lifts and rolls the robot; the second wheel comes down on the edge itself when the way of the hop fits the angle (6 to 13 deg askew). Not our
  torque (2 to 5 N m then) but the speed over the edge and the tread's spring. Locking the wheels takes 10 % off; pulling back with 100 N m for 50 ms 25 %, but tips and body
  get too much. Table: `cd mk3/bench/tools; python3 edgespeed.py 18 out.json '(12,15,18,20,24,30)' '(.3,.4,.5,.6,.7)' one up feel 'yaws=(0,2,4,6,8,10,13,17,25,30)' rep=2`
  (1,200 runs of 25 s, rows also in out.jsonl), then `python3 edgetab.py out.jsonl`.
- DETECTOR `ride.seen`: my 2 cm map and `height.steps` (the planner's tall_at) must both show an edge (the lower one at least half of the higher; then their mean counts), from 12 mm on.
  One map alone would slow 20 % of the way for nothing. Recordings: `bench/tools/pavetown.py` (needs autonomy), read by `townspeed.py`.
- MAP NOISE (map against truth along 432 m in the town, seed 41): steps over 2 / 4 / 8 / 16 cm 1.0 / 1.6 / 2.4 / 3.5 mm (sd); an edge of 21 mm rises over 8 to 10 cm. `worlds.as_seen` has the
  same numbers. A slope of 8 deg is a step of 11 mm over 8 cm: therefore the median over 0.6 m is taken off.
- FRONT TIP: above 0.28 m/s it hovers 15 mm (unseen edges hit it with 460 N before); it comes down to brake.
- `LowLevel.allowed(s, v, dt, height)`: the speed the robot would really go at, for the kinematic simulation (every 20 ms). There `ride.limit()` never changes, because only
  `feel()` refreshes it: mission times of c5 to c6rc3 are too good.
- ARMS: they touch only when both stand between 0.44 and 0.88 rad; least air on the way 6.6 mm (side by side, the CAD's own). `passing.py` counts (40 of 40 unfoldings, 24 of 24 with an arm
  that sticks, 61 of 61 foldings, 0 contacts). Table and hulls are made from the CAD by `clearance.py` (needs python-fcl and mk3/out/robot.glb).

## c7, the numbers of its release
The same 340 runs as c6 had, same seeds, all on one rented machine ("speed"; the bridge row again on the first one, with the final files). The robot never fell, body and arms touched nothing, no jam was reported where none was.
"Held" and "rubs" were read once by mistake: set down on an edge of 20 mm and told to stand (seed 717); it stood anyway.
| block | runs | arrived | inside | 15 Hz: along N | side N | edge N | flat N | 100 Hz: share of "never" |
|---|---|---|---|---|---|---|---|---|
| slabs, edges of 20 mm, seeds 1100 to 1123 and 1200 to 1223 | 48 | 48 | 40 | 508 | 62 | 696 | 1549 | 2.23 |
| edge up 30 mm | 12 | 12 | 12 | 102 | 15 | 430 | 621 | 0.38 |
| edge down 30 mm | 12 | 12 | 12 | 105 | 17 | 226 | 1029 | 0.38 |
| cable bridge, half of them with 4 kg, not asked for | 12 | 2 | 2 | 144 | 34 | 332 | 827 | 0.40 |
| smooth floor and slopes of 5 and 8 deg | 24 | 24 | 24 | 129 | 20 | 28 | 818 | 0.41 |
| stops from 0.5, 1, 2 (and twice 5) m/s, friction 0.9 and 0.5 | 38 | 34 | 34 | 136 | 30 | 0 | 620 | 0.40 |
| turns, 1 rad/s standing | 12 | 12 | 12 | 70 | 62 | 0 | 620 | 0.43 |
| turns, 2 rad/s standing | 12 | 12 | 6 | 87 | 78 | 0 | 620 | 0.61 |
| turns while driving 0.5 to 1.5 m/s | 48 | 46 | 38 | 131 | 102 | 0 | 620 | 0.66 |
| pushes of 50 N for 0.5 s, 0 / 0.5 / 1 m/s | 54 | 54 | 54 | 101 | 6 | 0 | 620 | 0.39 |
| turn on the spot on 5 and 8 deg | 12 | 9 | 9 | 73 | 63 | 0 | 619 | 0.41 |
| stand on 12 and 20 deg, across 5 | 24 | 24 | 24 | 81 | 7 | 0 | 661 | 0.28 |
| climb 12 deg and stop | 6 | 5 | 5 | 121 | 5 | 0 | 586 | 0.28 |
| climb 20 deg and stop (can, not may) | 6 | 1 | 1 | 153 | 5 | 0 | 529 | 0.28 |
| stand still 20 s, flat, 5 deg, on an edge | 20 | 20 | 20 | 67 | 27 | 580 | 1001 | 0.39 |
(`cd mk3/bench/tools; GYRA_MK3_SNAPSHOT=../../autonomy/tools/c7 python3 release.py 4 slabs 1100 out.json`, the other groups as for c6. Without the variable every tool here takes `mk3/control`, which is c6;
`jams.py` and the groups `lying` and `falls` need c7.)
Time for one step (500 a second, so 2 ms are there; processor time on a busy machine): mean 0.89 ms on slabs, 0.56 turning, 0.31 getting up, 0.59 on a kerb; 99 % below 5.6, 2.5, 2.5 and 3.6 ms, the steps
that read the map. c6: 0.70 and 5.0 on slabs. On the crowded rented machine 1.5 ms mean over all 340 runs, 10.6 ms at 99 %. On the robot the map has to be read beside the 500 Hz loop, not in it.
What is worse than c6, or different:
- One blow above "never" across the arm: slabs, seed 1104, 601 N on a tip at 1.06, while it reverses off a slab's edge. No tuning; it became the rule "not backwards over an edge of 20 mm".
- One front tip at 508 N along the arm (seed 1102; 383 again and again, 515 once).
- The cable bridge (45 mm) is meant to be refused unless the planner sets `climb_to`. Not asked for, 9 of 12 stopped before or on it and 3 went over all the same: probably where its map reads
  the bridge too low, it does not refuse. Asked for it, 10 of 12 as c6 (below).
- Stopping from 5 m/s counts 0 of 2 because it never reaches 5 m/s: the simulated battery's voltage now sags. The stop itself is 2.06 m.
- Turning on the spot on 5 and 8 deg drifts up to 23 mm (20 asked), climbing 20 deg goes at 0.22 to 0.40 of 0.5 m/s: as c6.

## c7, what it adds, counted once each
Jam table, getting up and falls were counted on 23 Dec before the last three changes: no pull-back of the wheels, "held" from 12 instead of 10 N m, silent on kerbs. None of them touches those manoeuvres;
rim, light rub, kerbs and the 340 were counted after them (the 340 but for the last one), and one getting up repeated with the final files gives the same digits.
- JAM (`control/jam.py`, no extra sensor). Two balances of what the motors do beyond what is explained: of the body about the axle (tilt, its acceleration, the tips' forces) and of the
  wheels on the ground (the push the accelerometer feels). What rubs between wheel and frame shows in both with the same size, a kerb or a push in one only. The smaller one counts.
  More than 6 N m for 0.25 s: that wheel gets no torque any more, the other one stops the robot, it stands on its arms, `ll.blocked` "left / right wheel jammed", `ll.jammed` 0 / 1, until
  `reset()` by a person. About 3 N m for 3 s: `ll.note` "wheel rubs", 0.2 m/s. A push that does not end (more than 12 N m, mean of 3 s: slabs read up to 10.9, a leaning person 15.5 to 16.9): `ll.note` "held", it stands 3 s and tries again.
  Counted with `bench/tools/jams.py 7 out.json` (64 runs; left and right, 0 and 4 kg, standing / 0.3 / 1.0 m/s; the force is the one at the gap, radius 0.31 m):
  | what | runs | lets go and stands | force in the first 0.5 s, most | after 0.5 s, most | at the end | stands after | way |
  |---|---|---|---|---|---|---|---|
  | jam of 6 N m | 12 | 12 | 19 N | 19 N | 0 | 0.8 to 1.7 s | 0.16 to 1.28 m |
  | jam of 12 N m | 12 | 12 | 39 N | 39 N | 0 | 0.45 to 0.7 s | 0.07 to 0.45 m |
  | jam of 30 N m | 12 | 12 | 97 N | 97 N | 0 | 0.4 to 0.5 s | 0.05 to 0.29 m |
  | rigid (90 N m), 1.0 m/s | 4 | 4 | 289 N | 123 N | 0 | 0.35 to 0.43 s | 0.20 to 0.27 m |
  | rigid (90 N m), 0.3 m/s | 4 | 4 | 152 N | 134 N | 0 | 0.4 s | 0.08 m |
  | rigid (90 N m), starting from standing | 4 | 4 | 15 N | 146 N | 0 | | 0.06 m |
  A hand: 140 N lasting, 280 N in the first half second. These are ISO/TS 15066's figures as quoted in secondary sources, not checked against the standard itself. Lasting is held but for one
  run (146 N, the one starting from standing); 280 N is passed by 3 % at 1.0 m/s, which it only drives on a floor known to be smooth. A rub of 3 N m is at the threshold: the final version reports it in 6 of 12 runs, the others drive on and say nothing.
  A person's 50 N on the rim in front, at the axle's height (final version, `jams.py 7 out.json 1700 soft`): "held" in 12 of 12. Driving, it stands after 2.2 to 2.5 s, from 0.3 m/s after 0.6 m, from
  1.0 m/s after 1.9 to 2.0 m; told to start, it pushes for 2.8 to 3.0 s before it notices, stands 3 s and tries again (0.8 to 0.9 m in the whole run).
  KNOWN LIMIT: 50 N on the TOP of the rim tip it over sideways (30 N m against the 32 its weight holds), 4 of 4. No controller cures that.
- GETTING UP (`release.py 7 lying 1900 out.json 12`): put down on its side at rest, 39 to 87 deg, any heading, grip 0.3 to 0.9. 12 without load and 12 with 4 kg: 24 of 24 stand after 5.3
  to 7.9 s, no contact of moving groups, nothing above "never", it leans again at most 14 deg (15 asked). Wheel at most 1,285 N empty (1,440 asked), up to 1,691 N with 4 kg: above
  1,440 in 10 of 12, below the 2,180 of "once". Turns at most 91 deg (90 asked).
- FALLS (`release.py 7 falls 1900 out.json 12`): 0.22 m empty and 0.20 m with 4 kg, any attitude: 24 of 24 stand again by themselves, no contact. KNOWN LIMIT: the fall bounces. In the first 1.3 s after
  the first landing a wheel gets up to 6,099 N, above the 2,180 N of the wheel's page ("once") in 18 of 24, and it leans beyond 15 deg again in 19 of 24; one arm once at 1.18 of
  "never". Wheel and frame are calculated for 11,000 N in that drop, so it does not break, but after every fall wheels, tyres and bearings have to be looked at.
- FASTER ON UNKNOWN GROUND: tried and NOT taken. If both wheels pull back with 30 N m for 80 ms right after the first wheel's blow, the second wheel lands before or behind the edge
  instead of on it: at 0.6 m/s 120 of 120 runs (12 to 30 mm, 0 to 30 deg, 0 and 4 kg) stay below 738 N, worst 725 N (c6 has 913 there); at 0.7 up to 805 N. But on slabs the body
  nodded 28 deg forward in 2 of 21 runs when both wheels were off the ground at that moment (c6: 6 deg). So c7 reacts as c6 and stays at 0.5 m/s. Who wants 0.6 has to
  end the pull by the body's lean, or take a wheel tested to 900 N.
- `ll.climb_to` (default 30 mm, set by the planner every tick): higher edges are refused, "not passable"; 45 and 60 mm refused 48 of 48, 30 mm driven 24 of 24. Kerbs of 100 mm nobody asked for are refused too, up and down (4 of 4).
- KERBS (`release.py 7 kerbs 2100 out.json 12`, the map as the robot makes it, 20 mm off, asked for with `climb_to`): not released.
  | kerb | runs | over | inside every limit | edge N | flat N | |
  |---|---|---|---|---|---|---|
  | up 100 mm | 12 | 6 | 5 | 629 | 886 | body touches once, 0.5 mm |
  | up 150 mm | 12 | 4 | 2 | 885 | 1401 | body touches twice, 0.8 and 1.6 mm |
  | down 100 mm | 12 | 12 | 11 | 190 | 1469 | one wheel load above 1,440 |
  | down 150 mm | 12 | 8 | 2 | 341 | 2591 | twice above the 2,180 of "once" |
  No fall. All older counts of kerbs (11 of 12, 9 of 12, the 200 mm of 22 Dec) are void for a robot with its own map: their map had sharp edges, the real one smears an edge over 8 cm.
  Typical failure: both wheels are up, then it waits for its rear arm. That the smeared map is the cause is likely, not proven (with the sharp map 2 of 3 of the same tries got over).
  Next step for whoever goes on: find the edge by the tyres' touch instead of the map.
- CABLE BRIDGE, 45 mm, with `climb_to` set to 0.045: 10 of 12, all 10 inside every limit, as c6. The other two, with 4 kg, get over but
  roll down at 1.00 and 1.01 m/s (1.0 asked). `release.py 1 bridge_asked 800 out.json`.
- INTERFACE OF C7, beyond c6's. To set every tick (what is older than 0.3 s counts as not said): `ll.free = (m ahead, m behind)`, `ll.arms_free` (nobody within reach of the arms),
  `ll.around` (m to the nearest person), optionally `ll.rooms` (m of free way per direction). Without them it stays lying after a fall, "no room for the arms". To read: `ll.jammed`, `ll.note`,
  `ll.blocked` with "left / right wheel jammed", "no room for the arms", "no room behind", "not passable".
- The search behind the gentle rise: `bench/tools/cem3.py`, result `bench/tools/getup_gen8.json`; x[:14] is `recover.RISE`, the rest FAST, SOFT, NEAR.

## What the kerb work of 22 Dec taught
- (Its counts with a map are void, see c7.) State of commit e8026d8 (19:40): with a TRUE map kerbs of 100 to 150 mm, up and down, 9 of 9 inside every limit (tips up to 217 N, side 62 N, edge 369 N, no body
  contact). With a map 20 mm off it still gets over, but the front tip hits the face (up to 1,900 N) and the rear arm touches the edge (2 mm).
- So the front tip now waits high in the air until the tyres touch the step (`gait.seen`, `_hover`), and the rear arm keeps 45 mm from the edge (`gait.arm_clear`).
  That broke the end of the climb: with only the front tip down nothing can hold against it, pressing or pulling with it drives the wheels backwards. There the body
  hangs, and its lean sets the speed (`self.lean` in `_follow`).
- With the front tip in the air the robot cannot brake either, so it has to come to the edge slowly (`TOUCH`): the raised arm moves the centre of mass forwards.
- A noisy map (5 mm) gives contact angles up to 0.27 rad on a level floor; the plan takes them for steps.
- The change for the end of the climb is in c7 (`autonomy/tools/c7/control/climb.py`), not in c6.

## Property of the robot: about 0.5 m/s at most on slabs with edges of 20 mm
Its own limit for an edge that one wheel meets before the other (it must not be thrown over sideways: `Ride.KICK_E`) sets 0.3 to 0.4 m/s. Without that limit course 705 went
at 0.49 instead of 0.37 m/s, and one edge load reached 698 N (600 allowed again and again). Decided: the limit stays, this is no open task.

## Open, for whoever goes on (nothing of it is under way)
- 100 slab runs on fresh seeds (`sts.py 4 slabs20 'range(700,800)' 1.0 ''`), 30 each with `TREAD=low` and `TREAD=high`; from the edge loads over 600 N per km and
  20,000 repeats follow the km the wheel lasts.
- Kerbs with the robot's own map (counts above). Seen in traced runs: the wheels slip on the edge halfway up, and the speed measured at the wheels says 0.18 m/s while the robot stands still:
  take the real speed from the filter (position, IMU). The front tip hits the face of the kerb when it is put up: place it from the first touch of the tyres.
- Tried and taken out: estimating the map's error along x from the height of the axle on the edge. 150 mm: 13 of 16 with it, 14 of 16 without.
- Falling off an unseen 30 or 40 mm edge on one side: it rolls on its shoulder and gets up; still to be counted. Cargo, turning radius.

## What the next owner must know
- Interface: `LowLevel(mass, up).step(s, v, w, dt, height, hold, request)` gives 4 torques; then `robot.apply(tau, ll.mast)`. `ll.mast` 1 = up. Folding waits for the mast.
- `ll.busy`: do not interrupt. `ll.blocked`: "slope", "side slope", "edge behind", "unseen edge", "no posture", "stuck". Backwards at most 0.5 m/s, turning at most 2 rad/s.
- Without 5 mm of progress for 1.5 s at a kerb (by position, not by the wheels, which may slip) it backs up 0.25 m and tries again, at most 4 times (`ll.retreat` is
  set), then stops and says "stuck". It refuses to back up if the ground map shows an edge behind.
  People behind it only the caller can see: v = 0 stops it.
- Speed over edges: `ride.v_edge` (see above). Slopes: across at most 5 deg, straight up or down at most 12 deg.
- Mast in sideways falls: its head meets the ground in 9 of 48 falls, at 0.4 to 1.6 m/s; without the mast's shape it would dip 7 to 76 mm (median 39).
- Never change `solref`/`solimp` of the tip contacts to pass a test. Do not tune on the "rough" street. The tread part of `sim/model.py` belongs to wheel and stairs.
- Helper scripts run inside `bench/tools`; their first line says how. Different machines give nearly the same digits, and only with the versions in `requirements.txt`: over 25 s of slabs the last digits
  can grow into another blow (seed 1102: 1,341 N along the front arm on one machine, 108 on another). Compare counts, not single runs.
