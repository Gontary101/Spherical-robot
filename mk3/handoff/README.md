# Where the Mk3 work stands (22 December 2026, 13:40 UTC)

For whoever goes on after a pause. One note per area lies beside this file (control, stairs, body, autonomy, world, town, nature, things, film, freeze);
an area without a note was interrupted before it could write one. The code on this branch is the state all of them worked on.

## Order of the whole job
1. Design, realistic and buildable, nearly a ball. 2. Prove it. 3. Control. 4. Finish everything. 5. Demo film. Then a larger world with missions, later a game.

## State
| area | state |
|---|---|
| wheel | shell, hub, bearings and pads keep their shape (5.389 kg per side). The old tyre law was WRONG: it left out the side pads, which carry too. New calculated law (crown + side pads + shell): 172 N at 2.5 mm on flat ground, at 3.6 mm on an edge, 540 N at about 6 mm on an edge, band about -20 / +40 %. The outer 13 mm of the side pads are printed solid (about +45 g per wheel). OPEN on the new law: drop limit (0.29 m so far), edge limits 540 / 820 N, fatigue of the shell corner at 107 mm. The belt is not needed for now |
| arms | all calculations passed; two accepted exceptions (one clutch alone 1.23, bearing 61902 in LC7 1.47) |
| body | stress and assembly passed; calc_plate.py: the folded arm touches the plate with a bearing at the pass mark, a rest at the tip is being added |
| whole robot | 1,007 parts, 34.69 kg, 0 overlaps, comes apart in order. Final freeze run NOT done: commit, then `tools/freeze_remote.sh COMMIT` (never tried as a whole), then `freeze.py --copy` |
| kerbs 45-200 mm | OLD TYRE LAW, as are slabs and drop-off below: to be run again. 300 of 300 climbed or descended, 244 inside every rule (frozen controller, new edge law). Hand-over at the end of the climb changed since: single starts only |
| slabs | OPEN, first priority: pitch of 12-22 deg came from hopping when stopping and starting; cause found and changed, one run only (19.5 -> 6.9 deg); 20 mm steps not at their target; counts of 100 runs missing |
| stairs | OPEN. Main fall found and fixed (one tread measurement decided where the front tip lands; now the mean of the flight): 2 of 8 became 7 of 8. With edge laws near the new one 23-24 of 24 climbs on TUNING seeds, largest peak 377 N. Missing: the new law in sim/model.py, 100 fresh climbs, the way down. Closed for the planner |
| drop-off | trial: 0 of 100 over the edge; the counted run waits for a controller that is steady on slabs |
| missions | "First aid" and "Fragile" done in the kinematic world only. In full physics "Fragile" FAILED (gave up 6.8 m before the desk after 99 s, cargo shock 1.85 g with 1.5 g allowed); the fix is written, not tested. Daily round: 12 of 20 steps |
| world | new town, trees, lobby, rain. J2: 503 objects, 0 overlaps, awning strips hover 2 mm. Stairs change now to 7 x 128.6 x 320 mm, then J3 is built fresh, checked and pinned. |
| localisation | the odometry of the simulation is ASSUMED (truth plus about 1 % drift). Real LiDAR odometry, loop closure and relocalisation are being built in slam/ (note: slam.md) |
| object recognition | planned, interface described in autonomy.md, no code |
| film | nothing final rendered. 1920x1080 at 192 samples: 44-62 s per frame on a T4 without robot and people |

## Rules that hold
- Physically possible only: no part may pass through another, in the robot, the world and the film. Every number in the texts is measured, also the bad ones.
- Edge loads on a main wheel: 540 N in every climb, 820 N once; flat 1148 N, repeated 838 N. Tip: 383 N per wheel, 515 N together, 80 N sideways. Body and arms never touch.
- Never "100 times better" as a blanket claim: docs/13 gives the real ratio of every front, also where Mk3 is worse (top speed).

## Rented machines (Google Colab, the owner's units)
`tools/colab.sh` is the official command line tool (google-colab-cli 0.8.1); the sign-in lies only in the container, not here. Three machines at once at most:
`speed` (T4, 1.32 units an hour, pictures), `sim` and `cad` (8 cores, 0.26 each). `tools/gpu.sh` and `tools/cpu.sh` copy, run and fetch; the paths at their head
are those of the old container. Keep 80 units for the final film. Stop the machines when nobody uses them: `colab.sh stop -s NAME`.
