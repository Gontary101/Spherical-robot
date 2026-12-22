# Low-level control (mk3/control, mk3/bench/lowlevel.py, mk3/bench/tools, tyre law in mk3/sim/model.py)
Everything here is simulation. The last RELEASED controller is c5 (`mk3/autonomy/tools/c5`). The candidate c6 is what lies in `mk3/control`; it is NOT released.

## Now
- State 22 Dec, 20:30 UTC. Tyre law 2.4 (tyre + hard cap beyond |y| = 128 mm, the wheel carries the larger of the two). The LiDAR mast moves in the physics.
- Works, mast up: stopping from 2 m/s in 0.52 m, 5 m/s in 2.82 m; stands on 20 deg slopes up to 45 deg off the fall line; climbs 28 deg (30 deg not).
- Works, mast up: kerb 150 mm up 12 of 12 and down 12 of 12 (map noise 4 mm, edge in the right place).
- Works, mast down: unfold, fold, 20 falls from 0.22 m (0.20 m with 4 kg) in ten attitudes, all get up, body never deeper than 0 mm (24 of 24).
- Kerbs with a wrong map (edge 10 or 20 mm off, 4 mm noise), seeds used for tuning: 100 mm 16 of 16, 150 mm 14 of 16, 200 mm 11 of 16 (without the shift estimate).
- FAILS: tip side load 115 N on 20 mm slabs with the mast up (12 runs, 90 allowed); 81 N in 16 other runs with the mast down. Cause not known yet.
- FAILS: turning on the spot on 12 and 15 deg; standing across 16 deg (24 mm drift); falls on 12 deg (5 of 12 pushes topple it, 1 of the 5 caught).
- Running: the map cases with the shift estimate, the mast sample with the mast down, how far the mast's head would dip below the ground in a fall.
- Next: 1. side load on slabs, 2. the 108 map cases on fresh seeds, 3. copy c6 as a snapshot and tell autonomy, 4. the tables below, both json files.
- Blocked by: nothing but computing time.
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
- Kerbs: place the front tip from the first touch of the tyres instead of from the map (stairs/ctl.py does it, `mem[22]`); that is the cure for 200 mm.
- Falling off an unseen 30 or 40 mm edge on one side: it rolls on its shoulder and gets up; still to be counted. Cargo, energy (Wh/km), step time, turning radius.

## What the next owner must know
- Interface: `LowLevel(mass, up).step(s, v, w, dt, height, hold, request)` gives 4 torques; then `robot.apply(tau, ll.mast)`. `ll.mast` 1 = up. Folding waits for the mast.
- `ll.busy`: do not interrupt. `ll.blocked`: "slope", "side slope", "edge behind", "unseen edge", "no posture", "stuck". Backwards at most 0.5 m/s, turning at most 2 rad/s.
- When it gets stuck at a kerb it backs up 0.25 m by itself and tries again, at most 4 times (`ll.retreat` is set). It refuses if the ground map shows an edge behind.
  People behind it only the caller can see: v = 0 stops it.
- Speed over uneven ground is v = c * sqrt(20 mm / height), slow where nothing was measured. Slopes: across at most 5 deg, straight up or down at most 12 deg.
- Mast in sideways falls: its head meets the ground in 9 of 48 falls, at 0.4 to 1.6 m/s.
- Never change `solref`/`solimp` of the tip contacts to pass a test. Do not tune on the "rough" street. The tread part of `sim/model.py` belongs to wheel and stairs.
- Helper scripts run inside `bench/tools`; their first line says how. Different machines give the same digits only with the versions in `requirements.txt`.
