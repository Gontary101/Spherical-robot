# Where the Mk3 work stands (22 December 2026, 13:40 UTC)

For whoever goes on after a pause. One note per area lies beside this file (control, stairs, body, autonomy, world, town, nature, things, film, freeze);
an area without a note was interrupted before it could write one. The code on this branch is the state all of them worked on.

## Order of the whole job
1. Design, realistic and buildable, nearly a ball. 2. Prove it. 3. Control. 4. Finish everything. 5. Demo film. Then a larger world with missions, later a game.

## State
| area | state |
|---|---|
| wheel | Tyre law 2 (crown + side pads with a closed solid rib + shell), calculated, not yet pressed: 172 N at 2.3 mm on flat ground, 3.3 mm on an edge, 540 N at 5.45 mm on an edge. calc_wheel: 110 checks pass, one of them compares sim/model.py with the solids. Edge limits 600 N repeated, 820 N once; drop 0.29 m empty, 0.25 m with 4 kg. Flat limits 1,440 N repeated, 2,180 N once. OPEN: in a TILTED drop (more than about 20 deg, from a few centimetres) the tread edge hits the side plate, never checked before; it becomes a designed rubber stop, plate and snout flange (about 300 MPa without it, yield 276) are being calculated. Until then the drop height of 0.29 m is NOT proven for tilted landings. Then: new pressed-in shape for the film |
| arms | all calculations passed; two accepted exceptions (one clutch alone 1.23, bearing 61902 in LC7 1.47) |
| body | stress and assembly passed; calc_plate.py: the folded arm touches the plate with a bearing at the pass mark, a rest at the tip is being added |
| whole robot | 1,007 parts, 34.83 kg, 0 overlaps, comes apart in order. Final freeze run NOT done: commit, then `tools/freeze_remote.sh COMMIT` (never tried as a whole), then `freeze.py --copy` |
| kerbs 45-200 mm | OLD TYRE LAW, as are slabs and drop-off below: to be run again. 300 of 300 climbed or descended, 244 inside every rule (frozen controller, new edge law). Hand-over at the end of the climb changed since: single starts only |
| slabs | law 2, few runs: 5 mm steps, 1.5 m/s asked: 1.34 m/s, pitch up to 7.3 deg, wheel 857 N. 20 mm steps, 1.0 m/s asked: 0.57 m/s, pitch up to 13.9 deg, wheel 1419 N: NOT inside the limits. One tyre losing 30 mm (unseen) or 40 mm of ground tips it over |
| stairs | UP, 7 x 128.6 x 320 mm, law 2, tuning seeds: 70 of 72 to the top (low 23, best 24, high 23 of 24), no fall, body never touches, worst edge load 592 N. Missing: seed 10603 stands still, unknown cargo mass, proof run 100 + 30 + 30. DOWN: 0 of 10, causes being looked for. Closed for the planner |
| drop-off | trial: 0 of 100 over the edge; the counted run waits for a controller that is steady on slabs |
| missions | "First aid" and "Fragile" done in the kinematic world only. In full physics "Fragile" FAILED (gave up 6.8 m before the desk after 99 s, cargo shock 1.85 g with 1.5 g allowed); the fix is written, not tested. Daily round: 12 of 20 steps |
| world | new town, trees, lobby, rain. J2: 503 objects, 0 overlaps, awning strips hover 2 mm. Stairs change now to 7 x 128.6 x 320 mm, then J3 is built fresh, checked and pinned. |
| localisation | the odometry of the simulation is ASSUMED (truth plus about 1 % drift). Real LiDAR odometry, loop closure and relocalisation are being built in slam/ (note: slam.md) |
| object recognition | planned, interface described in autonomy.md, no code |
| film | nothing final rendered. 1920x1080 at 192 samples: 44-62 s per frame on a T4 without robot and people |

## Rules that hold
- Physically possible only: no part may pass through another, in the robot, the world and the film. Every number in the texts is measured, also the bad ones.
- Edge loads on a main wheel: 600 N in every climb, 820 N once (tyre law 2); flat 2,180 N once, 1,440 N repeated. Tip: 383 N per wheel, 515 N together, 80 N sideways. Body and arms never touch.
- Never "100 times better" as a blanket claim: docs/13 gives the real ratio of every front, also where Mk3 is worse (top speed).

## Rented machines (Google Colab, the owner's units)
`tools/colab.sh` is the official command line tool (google-colab-cli 0.8.1); the sign-in lies only in the container, not here. Three machines at once at most:
`speed` (T4, 1.32 units an hour, pictures), `sim` and `cad` (8 cores, 0.26 each). `tools/gpu.sh` and `tools/cpu.sh` copy, run and fetch; the paths at their head
are those of the old container. Keep 80 units for the final film. Stop the machines when nobody uses them: `colab.sh stop -s NAME`.
