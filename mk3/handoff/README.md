# Where the Mk3 work stands (22 December 2026, 10:50 UTC)

For whoever goes on after a pause. One note per area lies beside this file (control, stairs, body, autonomy, world, town, nature, things, film, freeze);
an area without a note was interrupted before it could write one. The code on this branch is the state all of them worked on.

## Order of the whole job
1. Design, realistic and buildable, nearly a ball. 2. Prove it. 3. Control. 4. Finish everything. 5. Demo film. Then a larger world with missions, later a game.

## State
| area | state |
|---|---|
| wheel | shell, hub, bearings done (5.389 kg per side, drop 0.29 m empty, 0.25 m with 4 kg). The crown PAD changes once more: on an edge it folds solid at 170 N, the static load is 172 N; a stiffer one with a belt is being designed |
| arms | all calculations passed; two accepted exceptions (one clutch alone 1.23, bearing 61902 in LC7 1.47) |
| body | stress and assembly passed; calc_plate.py: the folded arm touches the plate with a bearing at the pass mark, a rest at the tip is being added |
| whole robot | 1,007 parts, 34.69 kg, 0 overlaps, comes apart in order. Final freeze run NOT done: commit, then `tools/freeze_remote.sh COMMIT` (never tried as a whole), then `freeze.py --copy` |
| kerbs 45-200 mm | 300 of 300 climbed or descended, 244 inside every rule (frozen controller, new edge law). Hand-over at the end of the climb changed since: single starts only |
| slabs | OPEN, first priority: pitch of 12-22 deg came from hopping when stopping and starting; cause found and changed, one run only (19.5 -> 6.9 deg); 20 mm steps not at their target; counts of 100 runs missing |
| stairs | OPEN, the largest gap: with the softer edge law only 2 of 8 climbs reach the top of 7 x 128.6 x 320 mm, none inside the 540 N limit (583-835 N); main fall: the front arm is still low after a crossing and hits the next riser. Closed for the planner |
| drop-off | trial: 0 of 100 over the edge; the counted run waits for a controller that is steady on slabs |
| missions | "First aid" and "Fragile" done in the kinematic world only. In full physics "Fragile" FAILED (gave up 6.8 m before the desk after 99 s, cargo shock 1.85 g with 1.5 g allowed); the fix is written, not tested. Daily round: 12 of 20 steps |
| world | new town, trees, lobby, rain in one joint picture (demo/world/pictures). Overlap check of that state FAILS: 24 overlaps, 7 hovering objects, being repaired. No state to pin yet |
| film | nothing final rendered. 1920x1080 at 192 samples: 44-62 s per frame on a T4 without robot and people |

## Rules that hold
- Physically possible only: no part may pass through another, in the robot, the world and the film. Every number in the texts is measured, also the bad ones.
- Edge loads on a main wheel: 540 N in every climb, 820 N once; flat 1148 N, repeated 838 N. Tip: 383 N per wheel, 515 N together, 80 N sideways. Body and arms never touch.
- Never "100 times better" as a blanket claim: docs/13 gives the real ratio of every front, also where Mk3 is worse (top speed).

## Rented machines (Google Colab, the owner's units)
`tools/colab.sh` is the official command line tool (google-colab-cli 0.8.1); the sign-in lies only in the container, not here. Three machines at once at most:
`speed` (T4, 1.32 units an hour, pictures), `sim` and `cad` (8 cores, 0.26 each). `tools/gpu.sh` and `tools/cpu.sh` copy, run and fetch; the paths at their head
are those of the old container. Keep 80 units for the final film. Stop the machines when nobody uses them: `colab.sh stop -s NAME`.
