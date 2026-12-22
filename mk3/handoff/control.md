# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. The last RELEASED controller is c5 (`mk3/autonomy/tools/c5`). The candidate c6 is what lies in `mk3/control`; it is NOT released.

## Now
- State 22 Dec, 23:25 UTC. Tyre law 2.4, masses "cad 22 Dec 35.52" (35.518 kg, table MASS in `sim/model.py`; the CAD's 35.540 kg is inside its tolerances).
- c6 is for: flat ground, slabs 20 mm, edges up to 30 mm, the cable bridge (45 mm, flanks 17 deg), slopes, falls, unfolding, getting up. Kerbs from 50 mm are c7.
- COUNT RUNNING since 22:54, seeds from 700, control/ and sim/ of commit d6b1038 + the climb.py of 22:54:
  `cd mk3/bench/tools && python3 release.py 4 edges+bridge+slabs+falls+stops+turns+slopes 700 out.json`. "inside" = no limit of any part exceeded; only that is quoted.
- Tuning seeds: edges 30 mm 12 of 12 inside, bridge 12 of 12, turning 40 of 40 (largest side load 75 N).
- New: turning at most 2.0 rad/s up to 0.4 m/s, 1.5 rad/s from 0.8 m/s, braking in a turn 3 m/s2 (`Drive.limits`); the front tip comes down to brake when the
  robot is 0.25 m/s too fast (`Footing.fast`); 3 s without 5 mm of progress: both tips down, back 0.25 m, 4 tries, "stuck" (`Climber.HANG`).
- FAILS: turning on the spot on 12 and 15 deg; standing across 16 deg (24 mm drift); pushes across a 12 deg slope (5 of 12 topple it, 1 of the 5 caught).
- c7 is what lies in `control/climb.py` now, being changed: kerbs 100 to 150 mm. True map: 100, 120, 150 up and 150 down inside every limit (one run each). Wrong map (20 mm off): being tested.
- Next: table of the count, copy to `autonomy/tools/c6`, then c7. Blocked by: nothing.
- Go on with: `cd mk3/bench/tools && python3 mapstat.py 4 '(50,-50,100,-100,120,150,-150)' '(-20,0,20)' '(5,)' 2 0` (last number: first seed; 0 to 11 are for tuning).

## What the kerb work of 22 Dec taught
- State of commit e8026d8 (19:40): with a TRUE map kerbs of 100 to 150 mm, up and down, 9 of 9 inside every limit (tips up to 217 N, side 62 N, edge 369 N, no body
  contact). With a map 20 mm off it still gets over, but the front tip hits the face (up to 1,900 N) and the rear arm touches the edge (2 mm).
- So the front tip now waits high in the air until the tyres touch the step (`gait.seen`, `_hover`), and the rear arm keeps 45 mm from the edge (`gait.arm_clear`).
  That broke the end of the climb: with only the front tip down nothing can hold against it, pressing or pulling with it drives the wheels backwards. There the body
  hangs, and its lean sets the speed (`self.lean` in `_follow`).
- With the front tip in the air the robot cannot brake either, so it has to come to the edge slowly (`TOUCH`): the raised arm moves the centre of mass forwards.
- A noisy map (5 mm) gives contact angles up to 0.27 rad on a level floor; the plan takes them for steps.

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
