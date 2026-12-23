# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. The last RELEASED controller is c5 (`mk3/autonomy/tools/c5`). The candidate c6 is what lies in `mk3/control`; it is NOT released.

## Now
State 23 Dec, 09:30 UTC. Released: only c5. In work, NOT released: c6 = `autonomy/tools/c6rc4` (driving), c7 = `autonomy/tools/c7rc` (falls, getting up, kerbs). Both hold
control/, sim/, bench/, spec.py and run where they lie. `mk3/control` is older (c6rc3). Every block that drives is counted with the map as the robot makes it in the town.
1. DECIDED: an edge counts where BOTH maps show it (`ride.seen`: my 2 cm map and `height.steps` = the planner's tall_at). By its own map outdoors at most `LowLevel.V_OWN`
   (1.0 m/s, being checked, may become 0.8 or 0.7; below 0.7: stop, ask the coordinator); 2.0 only while the planner sets `ll.smooth = True` ("floor known to be smooth").
2. OPEN: h = the largest edge both together miss more than once in 100 crossings (`missed.py`, 960 crossings, running). V_OWN = the highest speed at which the worst run stays under
   738 N for one edge of h up to 30 deg askew AND for three of them 0.3 or 0.6 m apart with the reaction to the first blow (`Ride.feel`, BLOW). `ride.EDGE_V` (speed for what it sees)
   is still a GUESS. Sweeps running: `edgespeed.py`.
3. So far (edge load N, worst of 4, 30 deg askew): 1.0 m/s one edge 10 / 12 / 14 mm 651 / 686 / 749, three 0.3 m apart 838 / 939 / 1,148: too fast. 0.8 m/s: 669 / 698 / 745 and
   736 / 752 / 767.
4. New: above 0.35 m/s the front tip hovers 15 mm (unseen edges hit it with 460 N before). Stops: 0.12 / 0.25 / 0.81 m from 0.5 / 1.0 / 2.0 m/s at friction 0.5.
5. Arms: 40/40 unfoldings, 24/24 with an arm that sticks, 61/61 foldings, 0 contacts, never less than 86 mm of way left before they could touch (6.6 mm beside each other: the CAD's).
6. Then: `release.py 4 floor 1500`, `slabs 1100`, `slabs 1200`, `edges+bridge 700` and `800`, `stops+turns+pushes+slopes+still 700`, `townspeed.py` on two missions (at most 10 % slowed
   without an edge, 40 % in all); when all pass, copy to `mk3/control`, `mk3/sim`, `mk3/bench` and `autonomy/tools/c6`, run the film's `released.sh`, tell stairs, autonomy, film, SLAM.

## c6 in detail
- MARKS. A run counts only when inside ALL limits: tip along the arm 383 N again and again / 515 once (below 15 Hz), tip sideways 90; below 100 Hz tip sideways 260 / 520,
  across the arm's plane 350 / 420; main wheel flat 1,440 / 2,180, on an edge 600 / 820; no contact of body or arms with anything. "Again and again" may be passed once a run.
  Smooth floor and slopes of 5 and 8 deg with the town's map: at least 0.8 of the speed asked at 1.0 and 2.0 m/s. No edge of 20 mm missed. Town: at most 40 % of the way
  slowed, at most 10 % of that without a true edge of 10 mm near. What the detector does not count is driven over at the speed for smooth ground, so THAT speed must
  hold for the largest edge that can hide. If both cannot be had: show the trade-off to the coordinator, no third rule.
- MAP NOISE (map against truth along 432 m in the town, seed 41): steps over 2 / 4 / 8 / 16 cm 1.0 / 1.6 / 2.4 / 3.5 mm (sd); largest edge in sight 5.5 mm (median), 11 (one
  place in ten), 14 (one in thirty); an edge of 21 mm rises over 8 to 10 cm. `worlds.as_seen` has the same numbers. White noise of 5 mm a cell (used before) is 3 times too rough.
  A slope of 8 deg is a step of 11 mm over 8 cm: therefore the median over 0.6 m is taken off.
- DETECTOR. Share of the town's way slowed without a true edge near (four missions, 430 m), counted from 10 / 14 mm: tall_at alone 55 / 34 %, the 2 cm map alone 33 / 18 %, both 8 / 3 %.
  My own (`ride.steps`): mean of 8 cm on each side, 2 cm left out on each side of the place. Recordings for this: `bench/tools/pavetown.py` (needs autonomy), read by `townspeed.py`.
- LAW: `cd autonomy/tools/c6rc4/bench/tools; python3 edgespeed.py 4 out.json '(6,8,10,12,14,16,18,20,24)' '(.3,.4,.5,.7,1.,1.5,2.)'` (1,008 runs of about 25 s; 16 a cell; rows also in
  out.jsonl). Per height the speed at which the WORST run stays within 90 % of "again and again" goes into `ride.EDGE_V`. Two edges in sight: that speed until 1 m after them.
- `LowLevel.allowed(s, v, dt, height)`: the speed the robot would really go at, for the kinematic simulation (every 20 ms). There `ride.limit()` never changes, because only
  `feel()` refreshes it: mission times of c5 to c6rc3 are too good.
- ARMS: they touch only when both stand between 0.44 and 0.88 rad; least air on the way 6.6 mm (side by side, the CAD's own). `arms.order` lets the second wait until the first is
  through (0.1 s). `passing.py` counts (contacts, least air). Table and hulls are made from the CAD by `clearance.py` (needs python-fcl and mk3/out/robot.glb).
  Folding only on ground up to 2 deg, else `blocked = "slope"`. A fall within the 0.5 s in which the arms come out finds them half out: a limit.
- PRICE of the interlock: falls caught on a slope of 5 deg 13 of 20 (before 18), 8 deg 14 of 24 (17 of 23), 12 deg 6 of 27 (7).
- c6 does not get up: a fall ends the run (`LowLevel.RISES = False`), because getting up passes the wheel's mark (2,242 and 3,819 N, 2,180 allowed). It trusts the way it is given.
- Missed marks that stay in the table: turning at 2 rad/s (16 of 24 inside), drift 26 and 24 mm on a slope (20 allowed), after a fall leaning again in 26 of 40.

## c7 in detail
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
- All parts of the bench (`python3 mk3/bench/lowlevel.py --procs 4`), then with `--cargo`. `out/bench_lowlevel.json` and `out/score_lowlevel.json` are OLD until then.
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
