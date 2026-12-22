# Final freeze run: every check, calculation and output on one commit (`mk3/cad/freeze.py`)

## Now
Changed 22 December, 21:12 UTC. **Not run yet as a whole:** it waits for "body frozen" (`body.md`) and "wheel frozen" (`wheel.md`).
- **Rehearsed on 22 December with the present commit** (mechanics, not results): commit taken out of git, build (1,055 parts, 35.23 kg), four cheap steps on the rented machine, results back, second call after
  the folder on the machine had been deleted (it went on), table and ten smallest margins written, `--table --copy` into a clone; the order in which all 24 steps start, with dummy steps on 8 and on 2 cores.
- **It fails now:** `calc arm`: bearing 61810 in the RS04, load case LC5, 0.94 of 1.0; the load case (300 N with 120 N sideways) is too hard, the body's owner sets it right with the final plates.
  `tilted drop`: the bulkheads. `to_sim`, as long as `sim/model.py` has no table `MASS`.
- **Not rehearsed:** all 24 steps in one go; `drawings`, `guide`, `mesh` and `packing` on the present body; the two heavy calculations inside the run (`room in the wheels`, `tilted drop`), alone they run.
- **Repaired today:** a step no longer starts before its cores and memory are free (`tilted drop` needs 22 GB); `room in the wheels` waits for the build it uses; both now count in the list of the
  smallest margins; `--table` writes and copies without repeating failed steps; the remote script goes on after its two hours and after a lost machine.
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
4. Look at `<work>/tree/mk3/out/freeze.md`: 24 passed, the right commit, "The 10 smallest margins" (below 1 only the two accepted ones in the table further down), no line "Not in this list".
5. `python3 mk3/cad/freeze.py --work <work> --table --copy` puts the results into `mk3/out` and `mk3/release`.
6. Look by eye at the building guide (`mk3/out/build_guide.pdf`: first page, body and wheel pages) and at the drawings of body and wheel in `mk3/release`.
7. Commit `mk3/out` and `mk3/release`.

## What the next owner must know
- `freeze.py` takes the commit out of git into a folder of its own; changes in the working tree cannot disturb it, and it names those that are not part of it.
- Cores and memory of the heavy steps stand in `HEAVY` in `freeze.py`. `plate under load` starts one process for every second core of the machine, whatever `--jobs` says.
- **Masses.** The simulation has its own table, `MASS` in `sim/model.py`, and reads no file. The step `to_sim` compares it with the CAD: whole mass within 0.3 kg, centre of mass 1.5 mm along x and z,
  inertia of the body 3 %, each wheel 0.1 kg. Inside: every simulation stays valid. Outside the step fails and says where: then `to_sim.py --table` prints the new table, and everything simulated with the
  old one has to be simulated again.
- The list of the smallest margins reads the calculations' own rows (`ROWS`), and for `fea`, `plate under load` and `tilted drop` the lines of their logs. If a log's form changes, the step appears under
  "Not in this list, no result".
- `calc_plate.py` still takes the bulkheads' screws as supports of the left plate; with both bulkheads on the right plate it must run without them (`body.md`).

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
