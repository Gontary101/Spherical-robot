# Wheel module (`mk3/cad/wheel.py`): two treaded half-spheres with hub, snout and drive shaft

## Now
Changed 23 December, 00:20 UTC. **Not frozen:** the design of the wheel is finished, its last check waits for the body.
- **Works** (calculated, nothing measured): `calc_wheel.py` 111 checks, 0 below their minimum, at 35.7 kg and 39.7 kg with cargo. Drop on any point without yield: 0.22 m empty, 0.20 m with 4 kg
  (first yield 0.226 / 0.206 m, frame taken as rigid). Straps, rim and snout stand 1,000 such landings; bearings and printed shell repeated: not calculated.
- **Limit:** on both wheels at once only with the body upright within 30 deg; tumbled or switched off 0.05 m, because the rims of the side plates meet the ground. Decided, no metal (reasons below).
- **Room round the wheel** (`calc_room.py`, body as of 18:44, frame as of 19:30): 1.26 mm or more in use (1.0 asked), 0.68 in a side blow of 400 N (0.5 asked), battery 1.77 and arches 1.68 in the
  landing (1.0 asked). That run had 2 items below their minimum: plate_L/R against the wheel's edge ring in the landing, 0.47 mm (0.5 asked). Cause: the check left out the bearings' play. Corrected;
  the 4 worst landings repeated: 0.66 mm. Forces with the correction, all pitches, nominal shell: 683 N on the rim, 0.82 mm of the strip left (0.5 asked), inner bearings 20.1 of 20.4 kN.
- **Waiting:** `calc_room.py`, because the body's plates change first. Adapted to the new body (mast box and bays hang on the ring between the drives); tried on a coarse mesh, it runs.
- **Next:** when the body is final, `calc_room.py` on it, the first run of the corrected check over all landings. 0 below their minimum: write "wheel frozen" here.
- **Blocked by:** the body (`body.md`). It is changing how the mast box is held; that changes holes, pockets and stiffness of the plates, and the check takes all of that from the body's files.
- **To go on:** `python3 mk3/cad/calc_room.py` (25 minutes on 4 cores, 10 GB); the last line must be `0 below their minimum`.

## What the next owner must know
**Files:** `wheel.py` (parts), `calc_wheel.py` (strength, drop, life), `wheel_fe.py` (shell, finite elements), `wheel_crown.py` (crown pad on ground and nosing), `tyre.py` (load against compression, for
`sim/model.py`), `calc_room.py` (distances, everything bent), `pad_shapes.py` (shape of the pressed tread, for the film). Contract and limits: `cad/README.md`, "wheel.py" and "The tyre". Printing, assembly, limits of use, service: `cad/PRINTING.md`.
`wheel.build()` also makes the ring between the two drives (`body.drive_axle`): it lies in the wheel's space, its design belongs to the body.

**Order of the checks after a change**
- Wheel, robot's mass (`M_ROBOT` in `iface.py`) or drop height: `calc_wheel.py`, then `calc_room.py`.
- Plates, arches, ring, battery line, anything outside abs(y) 48, or the frame's stiffness: `calc_room.py`.
- Tread or shell: `wheel_crown.py`, `tyre.py`, `calc_wheel.py` (fails when `sim/model.py` differs by more than 10 %), `pad_shapes.py`. Then every simulation and film recording is void.
- To use one build of the CAD for several checks: `freeze.py --tree --work DIR --prepare`, see `body.md`.

**Loads the body must bear from the wheel** (hub, both sides of the frame): 11.0 kN / 6.31 kN / 674 N m (35.7 kg from 0.22 m) and 9.34 kN / 7.22 kN / 600 N m (39.7 kg from 0.20 m), and 700 N on the rim of a side plate. `calc_drop.py` holds them.
On both wheels at once: 5.0 kN straight up at each hub (5.2 with cargo), at |y| 90 to 109, 36 g on the body for 12 ms.
The wheel's own largest force on the rim is 683 N (all pitches, nominal shell; in the last full run the softer shell gave less).

**Why things are as they are**
- 0.22 m, no longer 0.29: the old number stood on a guessed give of the frame. The new one takes the frame as rigid, the hardest case, so no change of the body can make it wrong. The static rating
  of the inner bearings sets it (1.01), then the straps of the disc (1.01 for 1,000 landings). Do not make parts heavier to raise it: the limit of 35.7 kg is used up.
- Rubber strip on the edge ring (`stop_strip`, 1 mm TPU): in a tilted landing the wheel's edge comes 8.7 mm inward and the seam is 3 mm wide, so it meets the rim of the plate as soon as the body is
  pitched by some 5 deg. The strip keeps metal off metal. It is a guard: `calc_wheel.py` does without its help.
- Arms must be stowed in a hard landing; beside a bent wheel their tips have no room (`calc_room.py` prints it for information).
- The side blow (LC3, 400 N with 268 N of weight) is asked 0.5 mm instead of 1.0: the tyre's friction cannot give so much force.
- Landing upright on the shoulder rib loads both hubs, every other landing one. The check must do both.

**Falls on both wheels with the body tumbled: the metal cure that was not taken** (model of two wheels, body and tread, nothing designed)
The rims of the side plates (r 287) stand 10 mm behind the crown (r 297). From 0.22 m the tread sinks 15 mm. With the body upright the flat belly is down, so it only matters from a pitch of some 35 deg on.
Decided on 22 December: no metal, a limit of 0.05 m for a tumbled robot (`cad/README.md`). Whoever wants more starts from curve D: ribs under the crown pad that buckle, crown 3 mm higher (radius 300).
| force of one wheel in kN at mm of travel | 3 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
|---|---|---|---|---|---|---|---|---|---|
| today | 0.4 | 1.1 | 1.6 | 2.0 | 2.5 | 3.0 | 3.5 | 4.1 | 4.6 |
| A: ribs that work from 7.2 mm on, law 2.4 kept to 2,180 N | 0.4 | 1.1 | 1.6 | 2.0 | 6.8 | 10.6 | | | |
| D: ribs from 4.7 mm on, crown 3 mm higher | 0.4 | 1.5 | 3.5 | 4.8 | 5.9 | 6.9 | 7.9 | 8.8 | 9.8 |

A allows 0.08 m (11.0 kN per wheel, 50 g). D allows 0.15 m (8.1 kN, 39 g), 0.18 m (9.6 kN, 47 g) or 0.22 m (11.7 kN, 57 g); today's tread gives 36 g. One more mm of travel saves about 2 kN and 8 to 10 g.
D changes the tread's law above 1,000 N on flat ground and above some 400 N on edges: every counted run would have to be repeated. A rubber strip on the rims instead gives about 100 g or more: no.

**Traps**
- `mk3/out/pad_on_edge.json` (shape of the pressed tread, for the film) is made by `python3 mk3/cad/pad_shapes.py`, which needs CalculiX (6 minutes on 4 cores). The table goes up to 2,200 N on flat ground since 23 December (`mk3/cad/pad_shapes.py`, for the film; the limits of use below are unchanged), edges up to 600 N: never stretch the
  last shape, add a load in `LOADS` instead. After a change of the tread it has to run again.
- Limits of the tyre: edge 820 N once, 600 N repeated; flat 2,180 N once, 1,440 N repeated. 0.29 m for the drop, 540, 838 and 1,148 N are older numbers: void.

**Open, only a real part can answer:** bending test of the shell's material before long use (`out/wheel_coupon.stl`, how: `cad/README.md`); tyre pressed on a scale against the table in `cad/README.md`.
