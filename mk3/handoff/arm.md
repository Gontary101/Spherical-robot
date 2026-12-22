# Arm: state for whoever goes on
## Now
22 December 2026, 23:30 UTC. The arm's design is finished; nothing is built or measured.
- **Works** (calculated): `calc_arm.py` with the new load case LC8, a tip lands on a stair. Limits for the controller: 600 N front, 570 N rear, along the arm at 100 Hz in the stairs' simulation, 0.39 / 0.32 m/s
  towards the stair. Its target of 515 N keeps a reserve of 1.17 and 1.1.
- **Does not stand:** the landing 13057_F of the first proof, 1,107 N at 100 Hz, 1.85 kN really on one front wheel: clutch bearing CSK15 at 0.73 of its static rating. The controller must not land like that.
- **Not proven:** the rear omni-wheels: up to 1.0 kN on one; above 222 N their rollers do not turn. Proposal, waits for the coordinator's yes: own rollers, polyurethane on a bronze sleeve, on the same pins. Also the bearing 61810 inside the RS04 (rows from `tilt.json`, owner: body).
- **Running:** nothing. Finite elements under LC8, 1.2 asked on yield: tip housing 1.40 (359 MPa at the front one, 7075-T6 sheet lasts 10,000 times at 452), hub 3.4, tube 3.6 on the 160 MPa of 6060.
- **Next:** when the stairs' second proof is done, take its hardest landings into `cad/landings/`, run `calc_land.py`, then `calc_arm.py`.
- **To go on:** `python3 mk3/cad/calc_land.py && python3 mk3/cad/calc_arm.py` (3 minutes); the last line must be `0 below their minimum`.

## What the next owner must know
- `cad/calc_land.py` calculates a landing again from a state saved in the simulation (`cad/landings/*.npz`, keys in its head text) and writes `cad/land.json`, which `calc_arm.py` reads. `--check` runs it with the
  simulation's own contact: it must give the recorded force; it did within 2 %. If not, the file and the model do not belong together.
- The simulation's peak in newtons means little (contact of 6 ms, critically damped, sampled every 2 ms). Its force at 100 Hz is usable; the real peak along the arm is 1.3 to 2.3 times that.
- A landing that some row does not stand is printed under the table as "beyond what is allowed, not judged", and the program still ends well. Read these lines.
- The front clutches are what decides when only one wheel lands. A heavier arm does not help; a softer tread does (force ~ stiffness^0.35), or landing on both wheels.
- The rear tip is calculated with the front wheel's polyurethane (a roller of the same stuff is 20 % stiffer, today's rubber one softer) and in three cases: both wheels on a roller, or one of them on the gap
  between two rollers (`GAP`, 1.5 mm). The gap is what sets the rear limit.
