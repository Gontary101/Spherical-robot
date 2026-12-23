# Arm: state for whoever goes on
## Now
**Verification branch.** The regenerated output-bearing table includes eight cases, with LC8 at 3,692.1 N against an assumed 4,150 N. The 110 arm checks include two LC7 exceptions below target. Three excluded landings exceed static ratings. The unsupported frame cases fail separately. See `mk3/handoff/load_path.md`. These results supersede the corresponding earlier claims below.

22 December 2026, 23:52 UTC. The arm's design is finished; nothing is built or measured.
- **Works** (calculated): `calc_arm.py` with the new load case LC8, a tip lands on a stair. Limits for the controller: 600 N front, 570 N rear, along the arm at 100 Hz in the stairs' simulation, 0.39 / 0.31 m/s
  towards the stair. Its target of 515 N keeps a reserve of 1.17 and 1.1.
  **Smallest reserve of the arm: the trunnion's 61902** when the inner rear wheel takes a landing alone, 1.1 at 515 N, 1.0 asked. It stays by decision of the coordinator; more would need another side plate.
- **Does not stand:** the landing 13057_F of the first proof, 1,107 N at 100 Hz, 1.85 kN really on one front wheel: clutch bearing CSK15 at 0.73 of its static rating. The controller must not land like that.
- **New:** the rear omni-wheels have rollers of our own (`omni_roller`: polyurethane on a bronze sleeve, 12 and 2 spare) on hardened pins; the vendor's do not turn above 222 N. Calculated for one wheel alone: 389 N
  again and again, 1.0 kN once. To be confirmed before the first stair: `cad/README.md`, "To test before the robot climbs".
- **Not proven:** wear of these rollers, a load on the very end of one, the bearing 61810 inside the RS04 (rows from `tilt.json`, owner: body).
- **Short blows across the arm** (N at 100 Hz, table and reasons in `cad/README.md`): sideways 260 again and again, 520 once; in the plane 350 / 420 with 120 N m of motor, 480 / 570 with 60 or less.
  "Once" sideways is provisional: the side plate and the 61810 in the RS04 are not confirmed above 98 N m of root moment (owner: body).
- **Running:** nothing. Finite elements under LC8, 1.2 asked on yield: tip housing 1.40 (359 MPa at the front one, 7075-T6 sheet lasts 10,000 times at 452), hub 3.4, tube 3.6 on the 160 MPa of 6060.
- **Next:** when the stairs' second proof is done, take its hardest landings into `cad/landings/`, run `calc_land.py`, then `calc_arm.py`.
- **To go on:** `python3 mk3/cad/calc_land.py && python3 mk3/cad/calc_arm.py` (3 minutes); the last line must be `0 below their minimum`.

## What the next owner must know
- `cad/calc_land.py` calculates a landing again from a state saved in the simulation (`cad/landings/*.npz`, keys in its head text) and writes `cad/land.json`, which `calc_arm.py` reads. `--check` runs it with the
  simulation's own contact: it must give the recorded force; it did within 2 %. If not, the file and the model do not belong together.
- The simulation's peak in newtons means little (contact of 6 ms, critically damped, sampled every 2 ms). Its force at 100 Hz is usable; the real peak along the arm is 1.3 to 2.3 times that.
- A landing that some row does not stand is printed under the table as "beyond what is allowed, not judged", and the program still ends well. Read these lines.
- The front clutches are what decides when only one wheel lands. A heavier arm does not help; a softer tread does (force ~ stiffness^0.35), or landing on both wheels.
- The rear tip is calculated with the front wheel's polyurethane (a roller of the same stuff is 20 % stiffer) and in three cases: both wheels on a roller, or one of them on the gap
  between two rollers (`GAP`, 1.8 mm). The gap is what sets the rear limit.
