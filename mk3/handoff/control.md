# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. The last RELEASED controller is c5 (`mk3/autonomy/tools/c5`). The candidate c6 is what lies in `mk3/control`; it is NOT released.

## Now
- State 23 Dec, 00:15 UTC. Tyre law 2.4 (stays), masses "cad 22 Dec 35.52". c6 = driving: flat ground, slabs 20 mm, edges up to 30 mm, cable bridge, slopes. NOT released.
  Kerbs from 50 mm are c7. Candidate, not counted: `autonomy/tools/c6rc2` (= `mk3/control`); c6rc is older and has both faults below.
- FIRST COUNT, seeds from 700, older state (inside every limit): edge up 30 mm 12/12, down 10/12, bridge 12/12 (6 with 4 kg), stops 24/24, turning 84/84, slopes 48/48.
  Slabs 0/24: all cross safely and inside every load, but at 0.29 to 0.43 m/s instead of 0.8 of 1.0.
- Cured since: (1) before an edge down driving and climber handed over to each other for ever (`LowLevel._edge`, `Climber.t_hang`); (2) standing, the robot held its place
  in the MAP: when the localisation jumped it drove after it, 0.6 m for 0.6 m, at 0.25 m/s (`Drive.JUMP`, `LEASH`, `Estimator.JUMP`; c5 has the same code).
- RULE: nothing below the planner may hold a place in the map. Being checked: slow creeping of the localisation, stopping in the climber, backing up.
- COUNTS to come: `cd mk3/bench/tools && python3 release.py 2 edges+bridge+slabs+stops+turns+slopes+still 700 out.json` (tip loads below 15 and 100 Hz, `BLOW` in
  bench/lowlevel.py) and `release.py 2 edges+bridge 800 out.json` (fresh). If both hold: copy control/, sim/, spec.py to `autonomy/tools/c6`.
- FALLS, first count: body on the floor in 4 of 40 (up to 3 mm; level landing, pitched 47 to 72 deg: rim of the side plates 10 mm behind the crown, the tyres give 13 to
  16 mm), #703 with 4 kg 522 N sideways below 100 Hz (520 never allowed). To be listed by pitch at the start, up to 30 deg and above; only the first group may be quoted.
- c7 in this order: (1) "the wheels carry nothing" (true within 0.3 s, from torque, speed, IMU; wheels calm when lifted) and belly down in free fall, as a sweep pitch 0 to
  180 deg x height 0.05 to 0.22 m with and without; then falls again on new seeds; (2) kerbs of 100 mm and more.
- FAILS: turning on the spot on 12 and 15 deg; standing across 16 deg (24 mm drift); pushes across a 12 deg slope (5 of 12 topple it, 1 of the 5 caught).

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
- Rolling away after a fall: state "falls on slopes up to x deg are caught within y m in z of 24". So far, 34 pushes of 40 to 100 N s per slope, mast up:
  5 deg 18 of 20 falls caught (90 % within 11 m), 8 deg 17 of 23, 12 deg 7 of 27.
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
- Speed over uneven ground is v = c * sqrt(20 mm / height), slow where nothing was measured. Slopes: across at most 5 deg, straight up or down at most 12 deg.
- Mast in sideways falls: its head meets the ground in 9 of 48 falls, at 0.4 to 1.6 m/s; without the mast's shape it would dip 7 to 76 mm (median 39).
- Never change `solref`/`solimp` of the tip contacts to pass a test. Do not tune on the "rough" street. The tread part of `sim/model.py` belongs to wheel and stairs.
- Helper scripts run inside `bench/tools`; their first line says how. Different machines give the same digits only with the versions in `requirements.txt`.
