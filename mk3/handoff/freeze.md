# Final freeze run: every check, calculation and output on one commit
1. When the body agent has written "body frozen" (the wheel and arm are): commit, then `mk3/handoff/tools/freeze_remote.sh <commit>` as a background command. It needs the rented machine `cad` and the scratchpad of this session, with `cad_setup.sh` as `arm/remote/setup.sh`; only its syntax is tested. Without them: `python3 mk3/cad/freeze.py --jobs 2 --copy` here, a few hours, 5 GB of free memory for `fea body`; started again it goes on where it stopped.
2. The remote run ends after 2 hours. If steps are missing then, repeat only the script's `$C run` and `$C get` lines: the whole script would sync the empty state again and start over. When all 22 steps have passed: `python3 mk3/cad/freeze.py --work <scratchpad>/arm/final/<commit>.back/frz --copy` puts the results into mk3/out and mk3/release (with a failed step it would repeat that step here).
3. Look at: the table in mk3/out/freeze.md (22 passed, the commit, "The 10 smallest margins", no line "Not in this list"); by eye the guide's first page (its text is new) and the body and wheel pages, and the drawings of body and wheel (those of the arm are looked at); in mk3/cad/README.md that no "PASSMARK" is left. Then commit mk3/out and mk3/release.
4. Not yet passed on the newest body: calc_plate.py to its end (its stresses hold, 1.19 times the minimum at least; the clearances under load were still running), drawings, BOM, guide, packing, to_sim, mesh. All the rest passed today on 310de3b or later, not all on one commit.

Ten smallest ratios of factor found to factor required so far (tree of 10:44 UTC, finite elements of wheel and body from earlier today; checks with equal numbers share a line). Below 1: accepted by the coordinator, not met.

| ratio | found / required | load case | part and check |
|---|---|---|---|
| 0.95 | 1.23 / 1.30 | LC7: 383 N + 80 N sideways on one tip wheel | one-way clutch of the arm's tip, if one of the two carries all the torque (accepted) |
| 0.98 | 1.47 / 1.50 | LC7 | 61902 trunnion bearing of the arm, static load (accepted) |
| 1.00 | 1.25 / 1.25 | 40 A steady, 80 A peak | the two AWG 10 wires battery bus L - contactor - motor bus L, current |
| 1.00 | 1.00 / 1.00 | computer at 25 W for hours, 30 C outside, still air | air in the computer's housing against the 60 C of the J401's data sheet (air flow estimated) |
| 1.00 | 1.51 / 1.50 | LC7 | bond of the skate wheel's boss on the arm's tip shaft (strength from the data sheet) |
| 1.01 | 1.01 / 1.00 | drop of 0.22 m, no cargo (the 0.29 m of this row is withdrawn; run again) | inner bearings of the wheel, static load |
| 1.01 | 1.52 / 1.50 | LC5: 300 N across + 120 N sideways on the arm | 61902 trunnion bearing, static load |
| 1.02 | 1.12 / 1.10 | all 12 V loads at once | converter D42V110F12, current |
| 1.03 | 1.54 / 1.50 | LC5 (arm); LC4, 120 N m (wheel) | 9 x M5 on the RS04's output: slip torque, dowels ignored |
| 1.03 | 1.55 / 1.50 | motor stalls against the stop at -90 deg, 120 N m | rubber cup of the arm's stop, mean pressure (next, also 1.03: printed shell at 1500 N, against 1.27 x strength) |
