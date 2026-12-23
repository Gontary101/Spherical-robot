# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. RELEASED for driving: c6 = `mk3/autonomy/tools/c6` (control/, sim/, spec.py), the same as `mk3/control` and `mk3/sim`. Older: c5.

## Now
State 23 Dec, 11:35 UTC. c6 is released and frozen (fingerprint b7a9c1faa81d: `cd mk3/autonomy/tools/c6; cat control/*.py sim/*.py | md5sum`). Everybody uses it.
1. Speeds: 0.5 m/s on ground it does not know (`LowLevel.V_OWN`), 0.4 over an edge both maps show, 0.40 to 0.25 where three edges or more are in sight (`ride.ONE`, `ride.ROW`),
   2.0 only while the planner sets `ll.smooth = True` every tick ("floor known to be smooth"). Default off.
2. A fall ends the run: it lies still and reports (`LowLevel.RISES = False`). Getting up is c7's.
3. Rule since 11:25: ONE last round, then freeze; what is not met is published as a measured number, not tuned again. Firm stay: nothing inside anything else, no load above
   "never", people's safety, no number better than measured.
4. Next, c7 (`autonomy/tools/c7rc`, works, NOT released), each once, in this order: the wheels feel a jam and a hand in the gap (below); getting up gently; a milder reaction to the
   first blow of an edge. What is not ready when the film records stays out.
5. Then: all parts of the bench with c6 (`python3 mk3/bench/lowlevel.py --procs 4`): `mk3/out/bench_lowlevel.json` and `score_lowlevel.json` are OLD (Mk3 of 22 Dec) until then.

## c6, the numbers of its release
One run of every block, map as the robot makes it in the town, noisy sensors 5 ms late. "Inside": arrived and inside ALL limits (marks below). No fall, no load above
"never", no contact of body or arms with anything, arms never touch each other, in any of the 340 runs.
| block | runs | arrived | inside | 15 Hz: along N | side N | edge N | flat N | 100 Hz: share of "never" |
|---|---|---|---|---|---|---|---|---|
| slabs, edges of 20 mm, seeds 1100 to 1123 and 1200 to 1223 | 48 | 48 | 44 | 377 | 82 | 778 | 1502 | 0.66 |
| edge up 30 mm | 12 | 12 | 12 | 92 | 14 | 429 | 620 | 0.38 |
| edge down 30 mm | 12 | 12 | 12 | 107 | 17 | 228 | 1048 | 0.32 |
| cable bridge, half of them with 4 kg | 12 | 10 | 10 | 141 | 51 | 409 | 1036 | 0.41 |
| smooth floor and slopes of 5 and 8 deg | 24 | 24 | 24 | 128 | 21 | 17 | 870 | 0.37 |
| stops from 0.5, 1, 2 (and twice 5) m/s, friction 0.9 and 0.5 | 38 | 36 | 36 | 136 | 31 | 0 | 620 | 0.40 |
| turns, 1 rad/s standing | 12 | 12 | 12 | 73 | 61 | 0 | 620 | 0.42 |
| turns, 2 rad/s standing | 12 | 12 | 6 | 86 | 73 | 0 | 620 | 0.58 |
| turns while driving 0.5 to 1.5 m/s | 48 | 45 | 38 | 134 | 89 | 0 | 620 | 0.59 |
| pushes of 50 N for 0.5 s, 0 / 0.5 / 1 m/s | 54 | 54 | 54 | 101 | 4 | 0 | 619 | 0.38 |
| turn on the spot on 5 and 8 deg | 12 | 9 | 9 | 72 | 62 | 0 | 619 | 0.39 |
| stand on 12 and 20 deg, across 5 | 24 | 24 | 24 | 82 | 7 | 0 | 661 | 0.28 |
| climb 12 deg and stop | 6 | 5 | 5 | 122 | 5 | 0 | 586 | 0.28 |
| climb 20 deg and stop (can, not may) | 6 | 0 | 0 | 149 | 5 | 0 | 529 | 0.32 |
| stand still 20 s, flat, 5 deg, on an edge | 20 | 20 | 20 | 67 | 26 | 577 | 999 | 0.39 |
(`cd mk3/bench/tools; python3 release.py 4 slabs 1100 out.json`, groups slabs 1200, edges+bridge 800, stops+turns+pushes+slopes+still 700, floor 1500; two rented machines, "speed" and "cad".)
Limits and missed marks, published as they are:
- Slabs with edges of 20 mm: 0.35 m/s on average (its property, see below). Two wheel loads above 600 N in 305 m of slabs, largest 778 N (820 once). In the town by the count of its
  edges: one in about 37 km.
- One hidden edge at 0.5 m/s, any angle, any height up to 30 mm: at most 703 N. At 0.6: 846 (24 mm). At 0.7: 807 (12 mm) to 1,119 N (30 mm). So 0.6 needs a wheel tested to 900 N.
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
- MARKS. Tip along the arm 383 N again and again / 515 once (below 15 Hz), tip sideways 90; below 100 Hz tip sideways 260 / 520, across the arm's plane 350 / 420; main wheel flat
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

## c7 in detail
- JAM (new, to be built): two balances must agree: the body about the axle (motors against tilt, acceleration, tip forces) and the motors against the push the whole robot shows. Jams of
  3 / 6 / 12 / 30 N m read 3.7 / 8.3 / 14 / 32; kerbs, bridge, pushes, slopes, stops at most 2.9 for 0.25 s. Two levels: 3 N m over 3 s "wheel rubs", stop and say so; 6 N m for
  0.25 s: that wheel lets go, the robot sits down on its arms and waits for a person. Cases: jams at 0, 0.3, 1 m/s, left and right, 4 kg; somebody leaning on the rim with 50 N at
  1 m/s (12 N m on one side). No false alarm in falls, stairs, kerbs, bridge, pushes.
- `ll.climb_to` (default 30 mm, set by the planner every tick): higher edges are refused, "not passable"; 45 and 60 mm refused 48 of 48, 30 mm driven 24 of 24.
- Fault to find: edge up 30 mm only 4 of 12 inside every limit (front tip up to 623 N, c6 has 79 N). Kerbs: 100 up 11/12, 150 up 9/12, 100 down 9/12, 150 down 12/12 over.
- Getting up gently: search by `bench/tools/cem3.py`, best so far `bench/tools/getup_gen8.json` (cost 9.2, 32 at the start; go on
  with `SN=<absolute path of c7rc> python3 cem3.py 5 8 20 out.json 8 getup_gen8.json`; x[:14] is `recover.RISE`, the rest FAST, SOFT, NEAR). Marks: 1,440 N on a wheel, 15 deg leaning again, yaw 90 deg.
- Then: falls on fresh seeds, listed by pitch at the start, body contact as a mark; same detector and law as c6; which arm goes first when it rolls away.

## What the kerb work of 22 Dec taught
- State of commit e8026d8 (19:40): with a TRUE map kerbs of 100 to 150 mm, up and down, 9 of 9 inside every limit (tips up to 217 N, side 62 N, edge 369 N, no body
  contact). With a map 20 mm off it still gets over, but the front tip hits the face (up to 1,900 N) and the rear arm touches the edge (2 mm).
- So the front tip now waits high in the air until the tyres touch the step (`gait.seen`, `_hover`), and the rear arm keeps 45 mm from the edge (`gait.arm_clear`).
  That broke the end of the climb: with only the front tip down nothing can hold against it, pressing or pulling with it drives the wheels backwards. There the body
  hangs, and its lean sets the speed (`self.lean` in `_follow`).
- With the front tip in the air the robot cannot brake either, so it has to come to the edge slowly (`TOUCH`): the raised arm moves the centre of mass forwards.
- A noisy map (5 mm) gives contact angles up to 0.27 rad on a level floor; the plan takes them for steps.

- State of c7, not in the tree: the change below to `control/climb.py`. With it: true map 100, 120, 150 up and 150 down inside every limit (one run each). Map 20 mm off
  (6 runs each, seeds 0 and 1), over / inside: +50 6/4, -50 6/6, +100 6/1, -100 6/6, +120 4/0, +150 3/0, -150 5/4 (edge loads up to 870 N, one fall at +150).
```diff
235a236
>     TOUCH = 0.20                           # m/s at which the tyres meet the edge
241d241
<         self.best, self.t_hang = None, 0.0                     # where it got on last (x, y in the world), s since then: outlive a new start at the same place
261c261
<         self.hang = False
---
>         self.best, self.t_hang, self.hang, self.lean = None, 0.0, False, None
317,321c317
<             self.far, self.t_low, self.given_up, self.hang = None, 0.0, False, False
<             if abs(v_cmd) < 0.01 or go != self.d:
<                 self.best = None
<             elif self.best is not None:
<                 self.t_hang += dt
---
>             self.far, self.best, self.t_low, self.given_up, self.hang = None, None, 0.0, False, False
323,324c319,320
<         if self.best is None or not -0.05 < (x - self.along(dict(pos=self.best))[0]) * go < 0.005:
<             self.best, self.t_hang = (s["pos"][0], s["pos"][1]), 0.0
---
>         if self.best is None or (x - self.best) * go > 0.005:
>             self.best, self.t_hang = x, 0.0
524a521,522
>         if d > 0 and not self.on[0] and abs(self.al) < 0.12:
>             boost, run, v = 0.0, False, min(v, self.TOUCH)     # on to the edge: with the front tip in the air it can hardly brake
588,590c586,594
<         if self.on[0] and not self.on[1] and abs(r.alpha) < 0.12:
<             # only the rear tip can hold against the front one: without it, pressing or pulling there would drive the wheels backwards
<             r.planted, r.pull, r.n0 = False, 0.0, 2.0
---
>         if self.on[0] != self.on[1] and abs(r.alpha) < 0.12:
>             # one tip holds against the other: alone, a front one that presses or pulls drives the wheels backwards, a rear one forwards. The body
>             # hangs, and its lean sets the speed: nose up for more, nose down for less
>             r.planted, r.pull, r.n0, r.hover = False, 0.0, 2.0, 0.012
>             self.lean = -s["pitch"] if self.lean is None else self.lean
>             self.lean += clamp(clamp(1.2 * (r.v - d * now), -0.17, 0.17) - self.lean, -0.8 * dt, 0.8 * dt)
>             self.phi, r.th = self.lean, -self.lean
>         else:
>             self.lean = None
```

## Property of the robot: about 0.5 m/s at most on slabs with edges of 20 mm
Its own limit for an edge that one wheel meets before the other (it must not be thrown over sideways: `Ride.KICK_E`) sets 0.3 to 0.4 m/s. Without that limit course 705 went
at 0.49 instead of 0.37 m/s, and one edge load reached 698 N (600 allowed again and again). Decided: the limit stays, this is no open task.

## Still to do after c6
- 100 slab runs on fresh seeds (`sts.py 4 slabs20 'range(700,800)' 1.0 ''`), 30 each with `TREAD=low` and `TREAD=high`; from the edge loads over 600 N per km and
  20,000 repeats follow the km the wheel lasts.
- c7, kerbs of 150 and 200 mm with a wrong map. Two causes, each seen in a traced run: (1) the wheels slip on the edge halfway up; the speed measured at the wheels
  says 0.18 m/s while the robot stands still, so the controller does not ask for more force. Take the real speed from the filter (position, IMU).
  (2) The front tip hits the face of the kerb when it is put up, and the robot is thrown back. Raise it before it can touch; place it from the first touch of the
  tyres instead of from the map (stairs/ctl.py does it, `mem[22]`).
- Tried and taken out: estimating the map's error along x from the height of the axle on the edge. 150 mm: 13 of 16 with it, 14 of 16 without.
- Falling off an unseen 30 or 40 mm edge on one side: it rolls on its shoulder and gets up; still to be counted. Cargo, energy (Wh/km), step time, turning radius.

## What the next owner must know
- Interface: `LowLevel(mass, up).step(s, v, w, dt, height, hold, request)` gives 4 torques; then `robot.apply(tau, ll.mast)`. `ll.mast` 1 = up. Folding waits for the mast.
- `ll.busy`: do not interrupt. `ll.blocked`: "slope", "side slope", "edge behind", "unseen edge", "no posture", "stuck". Backwards at most 0.5 m/s, turning at most 2 rad/s.
- Without 5 mm of progress for 1.5 s at a kerb (by position, not by the wheels, which may slip) it backs up 0.25 m and tries again, at most 4 times (`ll.retreat` is
  set), then stops and says "stuck". It refuses to back up if the ground map shows an edge behind.
  People behind it only the caller can see: v = 0 stops it.
- Speed over edges: `ride.v_edge` (see above). Slopes: across at most 5 deg, straight up or down at most 12 deg.
- Mast in sideways falls: its head meets the ground in 9 of 48 falls, at 0.4 to 1.6 m/s; without the mast's shape it would dip 7 to 76 mm (median 39).
- Never change `solref`/`solimp` of the tip contacts to pass a test. Do not tune on the "rough" street. The tread part of `sim/model.py` belongs to wheel and stairs.
- Helper scripts run inside `bench/tools`; their first line says how. Different machines give the same digits only with the versions in `requirements.txt`.
