# Final freeze run: every check, calculation and output on one commit (`mk3/cad/freeze.py`)

## Now
**Verification branch.** Start in a new directory with the current script. 28 steps including the build. The current scheduler counts the 27 entries in `STEPS` and the separate build. Old work directories lack evidence fingerprints. See `mk3/handoff/verification.md`.

At `b30959c` the saved run passed 26 steps. It did not include either the loaded plate or the arm calculation. At `2e7f77c`, a targeted repeat returned eight passes, one failure and 19 steps left out. It checked the loaded plate and the arm on the rebuilt assembly. The body check included nine more rows than the older run and exposed the unrestricted [peak-power shortfall](../cad/POWER.md). Combining the two records cannot establish a release. The [command study](../cad/DISPATCH.md) leaves that hardware verdict in place.

Changed 23 December, 00:28 UTC. **Not run yet as a whole:** it waits for "body frozen" (`body.md`) and "wheel frozen" (`wheel.md`).
- **Rehearsed on 22 December on the rented machine, body of 20:55** (mechanics, not results): commit out of git, build (1,055 parts, 35.23 kg), test_motion, wiring, bom, to_sim, packing, drawings, mesh passed;
  results back; second call after the folder there had been deleted; `--table --copy` into a clone; the order in which all 24 steps start, with dummy steps on 8 and on 2 cores.
- **What failed in the rehearsal, each checked alone since:** `sequence` (6 pieces of the mast stuck): passes with the new mast box, body of 22 December, evening (`body.md`). `calc arm` (61810 in the RS04): 0 below its
  minimum with the `tilt.json` of 20:35; a new one comes with the final plates. `tilted drop`: the frame, still in work (`body.md`). `release`, `guide` and `bom` changed on the evening of the 22nd, tried on parts only.
- **Not rehearsed:** all 26 steps in one go (new: `landing in time`, `modules in a landing`); `guide` inside the run (alone, without the mast: 48 pages, looked at, good); `room in the wheels` and `tilted drop` inside the run (alone they run).
- **Repaired today:** a step starts only when its cores and memory are free and what it needs has passed; `guide.py` had no title for the stage "axle"; a countersunk hole that ends in a wider bore was two
  holes on the drawing; `mk3/release` is 22 MB for git instead of 513 (shapes that repeat are written once), as zips with checksums and a README.
- **Next:** the order of the day below. **Blocked by:** body and wheel.
- **To go on:** `python3 mk3/cad/freeze.py --jobs 8` (8 cores, 40 GB: about 70 minutes, estimated from the single times; 2 cores: 2.5 hours, and 22 GB of memory all the same).

## Order of the day
1. `body.md` and `wheel.md` say "frozen", everything is committed. `C=$(git rev-parse --short HEAD)`. Nothing under `mk3/cad` changes until the end.
2. Run it, one of the two:
   - any machine with 8 cores and 40 GB: `python3 mk3/cad/freeze.py --rev $C --work ../frz --jobs 8`. Stopped or failed: the same command goes on with what has not passed. Setup: `mk3/requirements.txt` and
     CalculiX (`HANDOFF.md`, section 3).
   - the owner's rented machine `cad`, from the container that is signed in there: `mk3/handoff/tools/freeze_remote.sh $C` as a background command. All 8 cores: nobody else gets a lane meanwhile. It ends
     with `exit 0` when all steps passed, and names the folder with the results. After two hours the machine stops the job: call it again, it goes on.
3. A step failed: its log is in `<work>/log/`. A fault in the robot or a tool: repair, commit, start again at 1 with the new commit, because all steps must pass on **one** commit. To repeat a single
   step on the same commit: `--only "fea body"`.
4. Look at `<work>/tree/mk3/out/freeze.md`: 28 passed including the build, the right commit, "The 10 smallest margins" (below 1 only the two accepted ones in the table further down), no line "Not in this list", the last word FROZEN. NOT FROZEN because
   of lines without a reason: section "Accepted lines" below.
5. `python3 mk3/cad/freeze.py --work <work> --table --copy` puts the results into `mk3/out` and `mk3/release`. The loose STEP, STL and DXF files stay in `<work>`: git gets the zips.
6. Look by eye at the building guide (`mk3/out/build_guide.pdf`: first page, body and wheel pages) and at the drawings of body and wheel in `mk3/release`.
7. Commit `mk3/out` and `mk3/release`: about 22 MB in release, the guide 7 MB. No file may be larger than 10 MB, or `handoff/tools/save.sh` stops saving anything (its log says "too large").

## What the next owner must know
- `freeze.py` takes the commit out of git into a folder of its own; changes in the working tree cannot disturb it, and it names those that are not part of it.
- Cores and memory of the heavy steps stand in `HEAVY` in `freeze.py`. `plate under load` now uses the worker count reserved by the scheduler. Standalone use keeps one process per two reported cores unless `JOBS` is set. Each deformed mesh is reused only for pairs in a single load solution. A different direction, arm angle, bearing clearance or stiffness causes a new solution.
- On a slower machine, pass `--time-factor 2` to double the wall-clock allowance of each new step. A non-default allowance is recorded as `timeout_minutes` in that step. This changes neither the requested physical loads nor the checks. Previously failed steps require a fresh execution. On POSIX, a timeout terminates the worker's private process group, including its forked calculations.
- **Masses.** The simulation has its own table, `MASS` in `sim/model.py`, and reads no file. The step `to_sim` compares it with the CAD: whole mass within 0.3 kg, centre of mass 1.5 mm along x and z,
  inertia of the body about every axis 3 %, each wheel 0.1 kg. Inside: every simulation stays valid. Outside the step fails and says where: then `to_sim.py --table` prints the new table, and everything simulated with the
  old one has to be simulated again.
- The list of the smallest margins reads the calculations' own rows (`ROWS`), and for `fea`, `plate under load` and `tilted drop` the lines of their logs. If a log's form changes, the step appears under
  "Not in this list, no result".
- `GYRA_KEEP=<folder>` lets `calc_drop.py` store its mesh and its solution there: a run that breaks off in the evaluation goes on from them. Not for the freeze run: it starts from nothing.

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

## Not proven: the maker states nothing
The calculations (`calc_landing.py`, `calc_modules.py`) prove how these parts are held, not that they work afterwards. Loads: hardest landing (0.22 m empty, 0.20 m with 4 kg), upwards | sideways, for some milliseconds; numbers of
build h9a, renewed with the final one. What closes this: the drop test of the finished robot in the building guide (50 mm, then 100, then 220).

| part | load calculated | what the maker says |
|---|---|---|
| Livox Mid-360 (LiDAR) | 34 g and 147 g sideways | no shock rating; manual: do not drop |
| 2 x RealSense D435i | 37 g and 138 g sideways | none in the data sheet of March 2026 |
| 4 x RS04 (drives, arms) | 70 g and 54 g sideways | none; nor a tilting moment for the output bearing (bench test, `cad/README.md`) |
| Orin NX with J401 | 51 g and 135 g sideways | none found; the module's data sheet DS-10712-001 could not be reached |
| RUT241 (router) | 25 g and 123 g sideways | tested after IEC 60068-2-27, level not published |
| STS3250 (servo of the mast) | 42 g and 161 g sideways | none |
| speaker, emergency stop, sockets | 60 g and 83 g sideways | none |

## Accepted lines
`freeze.py` ends with a list of every line of any output that says "not proven", "not judged", "not possible", "violation", "low", "skipped", "accepted", "stuck", "beyond what is allowed" or `  < mark`, and says
NOT FROZEN (exit code 1) while one of them is not here with a reason. A reason holds for exactly that line, numbers included: if a number changes, somebody has to look again. Copy the row from the end of
`mk3/out/freeze.md` (or from `python3 mk3/cad/freeze.py --lines <folder with logs>`) and replace REASON by why it is right and who decided it. The run itself need not be repeated for that:
`python3 mk3/cad/freeze.py --work <work> --table`.

| step | line | reason |
|---|---|---|
| shell model | pinched cylinder: 1.8203e-05, reference 1.8248e-05, error -0.2 % | Reviewed by Codex on 23 December. The displayed values give a relative error of −0.247% before rounding the percentage. This is the numerical benchmark in wheel_fe.py. It establishes no structural margin. |
| sequence | taken as delivered, not proven: 29 bought items of several parts | Reviewed by Codex on 24 December. The scope starts at vendor delivery. sequence.bought_together groups the parts of purchased assemblies and prove checks that every component is COTS or that the process specifies delivery assembled. Their installation and removal on the robot remain in the collision proof. Supplier manufacturing and incoming inspection require separate records. |
| sequence | not proven here, 44 pairs that snap in: arm_stop_cup_F# / arm_stop_post_F# over 4.6 mm; arm_stop_cup_R# / arm_stop_post_R# over 4.6 mm; circlip_L / snout_L over 4 mm; circlip_R / snout_R over 4 mm; edge_ring_L / stop_strip#_L over 3 mm; edge_ring_R / stop_strip#_R over 3 mm; shell#_L / side_pad#_L over 4 mm; shell#_R / side_pad#_R over 4 mm | Reviewed by Codex on 24 December for the rigid motion proof only. Each named pair is an intentional retention interface. The free travel exemption ends at its declared engagement depth and no other contact is excluded. Ring seating, post cups and elastomer snap forces need bench checks. A successful rigid path alone cannot qualify their strength, life or hand force. |
