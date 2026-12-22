# Where the Mk3 work stands (22 December 2026, 18:50 UTC)

For whoever goes on after a pause. One note per area lies beside this file (control, stairs, body, autonomy, world, town, nature, things, film, freeze);
an area without a note was interrupted before it could write one. The code on this branch is the state all of them worked on.

## Order of the whole job
1. Design, realistic and buildable, nearly a ball. 2. Prove it. 3. Control. 4. Finish everything. 5. Demo film. Then a larger world with missions, later a game.

## State
| area | state |
|---|---|
| wheel | Tyre law 2 (crown + side pads with a closed solid rib + shell), calculated, not yet pressed: 172 N at 2.3 mm on flat ground, 3.3 mm on an edge, 540 N at 5.45 mm on an edge. calc_wheel: 110 checks pass, one of them compares sim/model.py with the solids. Edge limits 600 N repeated, 820 N once; flat 1,440 N repeated, 2,180 N once. DROP HEIGHT 0.22 m empty (35 kg), 0.20 m with 4 kg (0.29 / 0.25 m are withdrawn): any point of the wheel, any pitch, repeated, no yield, calculated with a rigid frame, so later changes to the frame cannot lower it; ground at most 12.6 kN, bearings 20.1 of 20.4 kN. A TPU strip guards the tread edge (from 5 deg pitch the wheel touches the plate's rim). OPEN: battery line and plate line, room check with the new plate and ring, then frozen |
| arms | all calculations passed; two accepted exceptions (one clutch alone 1.23, bearing 61902 in LC7 1.47) |
| body | Ring between the two drives (one bench unit "axle") and a tube arch on each plate are in the CAD. Landing from 0.22 / 0.20 m, all pitches: side plates in 6061-T6 factor 2.2, ring 2.1, ring screws 1.9, drive housing 2.4 and its rear threads 1.3 (alloy ASSUMED, ask the maker). OPEN: both bulkheads beside the axle (0.5) and the ends of pan and deck (0.7-1.0), changed, next run waits. 50 N on the rim: 1.8 mm, 0.6 mm stay free, contact at 66 N. Folded arm: rubber rest at the tip |
| whole robot | about 35.2 kg as built; limit 35.3 kg (the owner accepted 0.2 kg over the old 35.0 on 22 December). 0 overlaps on the last whole run (before ring and arches). Final freeze run NOT done: commit, then `tools/freeze_remote.sh COMMIT` (never tried as a whole), then `freeze.py --copy` |
| kerbs 45-200 mm | OLD TYRE LAW, as are slabs and drop-off below: to be run again. 300 of 300 climbed or descended, 244 inside every rule (frozen controller, new edge law). Hand-over at the end of the climb changed since: single starts only |
| slabs | law 2, few runs: 5 mm steps, 1.5 m/s asked: 1.34 m/s, pitch up to 7.3 deg, wheel 857 N. 20 mm steps, 1.0 m/s asked: 0.57 m/s, pitch up to 13.9 deg, wheel 1419 N: NOT inside the limits. One tyre losing 30 mm (unseen) or 40 mm of ground tips it over |
| stairs | UP, 7 x 128.6 x 320 mm, law 2, tuning seeds: 70 of 72 to the top with the empty robot; worst corner (4 kg, friction 0.6, cargo mass unknown to the controller) 11 of 12, 10 inside every limit, worst edge 422 N. Stuck climbs now end supported. OPEN: way back near the top (1 of 18 falls back), then the proof run 100 + 30 + 30. DOWN nose first 0 of 16; tail first 8 of 10 to the end, 1 of 10 inside every limit, in training. Closed for the planner |
| drop-off | cause of the failures: scan matching slipped along a lone wall (off now) and a rim one cell too far out (corrected). One speed law for feet and tyres: 1 m 30 runs, 150 mm 15 runs: nothing inside the 0.10 m margin, nothing beyond, no fall (controller c5, reserve 0.24 m). Older numbers are void. Counted runs come with c6 and reserve 0.20 m |
| missions | "First aid" and "Fragile" done in the kinematic world only. In full physics "Fragile" FAILED (gave up 6.8 m before the desk after 99 s, cargo shock 1.85 g with 1.5 g allowed); the fix is written, not tested. Daily round: 12 of 20 steps |
| world | new town, trees, lobby, rain. J3b: 504 objects, overlap, loose and selfcut checks PASS (3 named exceptions). J4 = J3b + lane, passage, zebra crossing, from the tracked files only, is being built and will be pinned |
| localisation | slam/ (note: slam.md): own filter (IMU + small_gicp) on 4 fresh drives of 357 m with sensor faults: 0.34-0.40 % over 100 m, heading 0.48-0.90 deg at most. OPEN: the map leans 13-15 deg (vertical taken while speeding up). Loop closure and relocalisation come next. The simulation still uses an assumed odometry (truth plus about 1 %) |
| object recognition | steps 1-3 done (recognition/, note recognition.md): D-FINE-S; people by day 108 of 113, night 30 of 53; ball by day 42 of 56. Being linked to navigation and missions now |
| film | nothing final rendered. J3, kerb with robot, person and wind on a T4: 77 s per frame, about 54 s with noise threshold .03 (flicker in motion not checked yet). render.py renders shot by shot, on several cards |

## Rules that hold
- Physically possible only: no part may pass through another, in the robot, the world and the film. Every number in the texts is measured, also the bad ones.
- Edge loads on a main wheel: 600 N in every climb, 820 N once (tyre law 2); flat 2,180 N once, 1,440 N repeated. Tip: 383 N per wheel, 515 N together, 80 N sideways. Body and arms never touch.
- Slopes: across at most 5 deg, straight up or down at most 12 deg, no turning above 5 deg (a sideways bump of 13 N s topples it across 12 deg; a fallen robot can roll away). Drop 0.22 m empty, 0.20 m with 4 kg.
- LiDAR mast: up whenever the robot drives, climbs or works, down only as a ball, unfolding and getting up. Sideways falls with the mast up: the LiDAR's head meets the ground in 9 of 48, each counts as a damaged mast (rods bend from about 290 N). A cure in the CAD is being looked at and does not hold up the freeze.
- Tip side load: aim at 80 N, 90 N allowed (calc_arm.py with 90 N: 72 checks, 0 below, lowest 1.05).
- Stairs: the front depth camera must see (the LiDAR sees nearly nothing from a step); no picture = wait, then back down. No stairs with open risers.
- Film, mist and sun rays: 0.8 outside, 0.6 in the library lobby, none in "wide" and the workshop (decided 22 December); mixed in when grading, no new render needed to change it.
- Never "100 times better" as a blanket claim: docs/13 gives the real ratio of every front, also where Mk3 is worse (top speed).

## Rented machines (Google Colab, the owner's units)
`tools/colab.sh` is the official command line tool (google-colab-cli 0.8.1); the sign-in lies only in the container, not here. Three machines at once at most:
`speed` (T4, 1.32 units an hour, pictures), `sim` and `cad` (8 cores, 0.26 each). `tools/gpu.sh` and `tools/cpu.sh` copy, run and fetch; the paths at their head
are those of the old container. Keep 80 units for the final film. Stop the machines when nobody uses them: `colab.sh stop -s NAME`.
