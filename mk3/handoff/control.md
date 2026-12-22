# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. The last RELEASED controller is c5 (`mk3/autonomy/tools/c5`). The candidate c6 is what lies in `mk3/control`; it is NOT released.

## Now
- State 22 Dec, 21:30 UTC. Tyre law 2.4 (tyre + hard cap beyond |y| = 128 mm, the wheel carries the larger of the two). The LiDAR mast moves in the physics.
- Works, mast up: stopping from 2 m/s in 0.52 m, 5 m/s in 2.82 m; stands on 20 deg slopes up to 45 deg off the fall line; climbs 28 deg (30 deg not).
- Mast up or down makes no difference (12 runs each: kerb 150 mm up 12/12, down 12/11, slabs, pushes on 12 deg), so tables made with the mast down stand.
- Works: unfold, fold, 20 falls from 0.22 m (0.20 m with 4 kg) in ten attitudes, all get up (24 of 24).
- Kerbs with a wrong map (edge 10 or 20 mm off, 4 or 5 mm noise), tuning seeds: 50 mm 12 of 12, 100 mm 28 of 28, 150 mm about 5 in 6, 200 mm about 2 in 3.
- Side load of the front tip on 20 mm slabs: was up to 127 N (90 allowed), because it met slab edges sideways. It now also looks at the ground beside its
  wheels and lifts in time (`Footing.BESIDE`): at most 70 N on the seven worst seeds. Not yet proven on fresh ones.
- FAILS: turning on the spot on 12 and 15 deg; standing across 16 deg (24 mm drift); pushes across a 12 deg slope (5 of 12 topple it, 1 of the 5 caught).
- Running: kerbs of 50 and 100 mm with the new look beside the tip. Next: the CAD's masses (35.23 kg) as a fixed table in `sim/model.py`, a short sample,
  then the counted runs on fresh seeds: 24 slab runs, 108 kerbs with wrong maps. Then c6 is copied to `autonomy/tools/c6`.
- Blocked by: the masses file from the CAD.
- Go on with: `cd mk3/bench/tools && python3 mapstat.py 4 '(100,150)' '(-20,-10,10,20)' '(4,)' 4 300` (last number: first seed; 300 and up are unused).

## Conditions for c6 (nothing more)
1. 100 and 150 mm pass with wrong maps on seeds nobody has used: `mapstat.py` with shifts (-20,-10,10,20) noise 4, and (-20,0,20) noise 5, also down 150.
   200 mm may stay a known limit: the planner then takes kerbs up to 150 mm.
2. Mast sample, 12 runs each: `MAST=1` and `MAST=0` in front of `mapstat.py 4 '(150,-150)' '(0,)' '(4,)' 12 200`, `sts.py 4 slabs20 'range(600,612)' 1.0 ''`,
   `PUSH=65,130,.2 python3 awaystat.py 4 12 '(12,)' ''`.
3. Slabs and slopes unchanged: `python3 mk3/bench/lowlevel.py --dry --procs 4 slopes stops`; slabs: no fall, pitch under 8 deg, edge at most 600 N, side at most 90 N.
Release = copy `control/*.py sim/model.py sim/worlds.py spec.py` to `autonomy/tools/c6/` (same tree as c5) and use it with `GYRA_MK3_SNAPSHOT`.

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
