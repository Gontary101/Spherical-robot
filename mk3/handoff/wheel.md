# Wheel module (`mk3/cad/wheel.py`): two treaded half-spheres with hub, snout and drive shaft

## Now
Changed 23 December, 11:15 UTC. **Not frozen:** the wheel is finished, its last check waits for the body's new printed rim.
- **Works** (calculated, nothing measured): `calc_wheel.py` 111 checks, `calc_arm.py` 105 checks, 0 below their minimum (35.7 kg, 39.7 kg with cargo). Drop without yield 0.22 m empty, 0.20 m with 4 kg.
- **The edge force:** in a tilted landing the wheel's edge comes in by up to 8 mm at the rim of the side plate, seam 3 mm. A metal rim takes 0.94 kN there; pan and deck do not bear it.
- **Way out, chosen and accepted:** a printed rim of its own (PA12, five segments a side) that bends aside; the metal ends at r 246. Draft in the body's working copy, not in the repository's `body.py` yet.
  On that draft, full solid elements of the ring, held by its nuts: 44 N at 23 C, 61 N at -10 C with bad tolerances (limit 170 N), strain 2.1 of 2.5 %. The frame in that run is the fast model: **not proven on its full mesh.**
- **Ways that are out:** cut-back rim, shims at the ends of pan and deck (factor 0.35 and 0.78), slots in the metal rim (435 N; only reserve). Reasons below.
- **Running:** first trial of `calc_room.py` with the ring in it, coarse frame.
- **Next:** `calc_ring.py` and `calc_room.py` on the body's final solids. Both 0 below their minimum: write "wheel frozen" here.
- **Blocked by:** the body (`body.md`): its falls on the new shape, then its files in the repository.
- **To go on:** `python3 mk3/cad/calc_ring.py` (ring alone, some 10 minutes, 8 GB, needs pypardiso), then `python3 mk3/cad/calc_room.py` (half an hour, 14 GB). Last line of both: `0 below their minimum`.

## What the next owner must know
**Files:** `wheel.py` (parts), `calc_wheel.py` (strength, drop, life), `wheel_fe.py` (shell, finite elements), `wheel_crown.py` (crown pad on ground and nosing), `tyre.py` (load against compression, for
`sim/model.py`), `calc_room.py` (distances, everything bent), `pad_shapes.py` (shape of the pressed tread, for the film). Contract and limits: `cad/README.md`, "wheel.py" and "The tyre". Printing, assembly, limits of use, service: `cad/PRINTING.md`.
`wheel.build()` also makes the ring between the two drives (`body.drive_axle`): it lies in the wheel's space, its design belongs to the body.

**Order of the checks after a change**
- Wheel, robot's mass (`M_ROBOT` in `iface.py`) or drop height: `calc_wheel.py`, then `calc_room.py`.
- Plates, arches, ring, battery line, anything outside abs(y) 48, or the frame's stiffness: `calc_room.py`.
- Tread or shell: `wheel_crown.py`, `tyre.py`, `calc_wheel.py` (fails when `sim/model.py` differs by more than 10 %), `pad_shapes.py`. Then every simulation and film recording is void.
- To use one build of the CAD for several checks: `freeze.py --tree --work DIR --prepare`, see `body.md`.

**The printed rim of the side plates** (`calc_ring.py`, drawn in `body.py`)
- Section: web r 238 to 279, |y| 60 to 61.5; lip r 279 to 287, |y| 60 to 65, light line behind it; strip of carbon 3 x 2 mm at r 281 to 283 through the joints, taped, from -11 to 191 deg; flange r 228 to 238 under the
  plate's end (milled to |y| 61.6, end at r 246 rounded) and under the arch, 27 screws M3 a side. Ends at -39 and 219 deg, joints at 25, 66, 114, 155 deg. 140 g a side, lowest mode 70 Hz.
- Landing (full solid elements of the ring, held only at its nuts; frame by the fast model): 44 N at most, 2.10 % of strain at the web's root (r 238, 159 deg). At -10 C and with its face 0.5 mm further out 61 N and 2.11 %.
- Rule for a hand (replaces "no contact at 50 N, seam 2.4 mm"): touching the turning wheel is allowed, on rubber or round edges, and it springs back. Opposite the lip stands the rubber of the crown pad, 7.2 mm away (|y| 72.2; only the tread's edge above r 289 is at 68): it touches at 14 to 37 N, strain 0.8 to 2.5 %, just at the limit at 30 and 150 deg; of 50 N up to 36 N then press on the wheel. (Older 6 to 15 N and 44 N were for 3 mm: too careful.)
- **Rubbing** at 1 m/s (friction 1.0 assumed, by hand, `calc_ring.rubbed`): 44 N of the 50 (now 36 N, so a fifth less of all that follows) give 44 W and 12 N m on the drive, the lip's face some 115 C within seconds, its other side 43 C after half a minute, 60 C after 45 s. 3 N m, the threshold
  of the jam detection: 11 W, 47 C, harmless. PA12 stands it, the rubber strip may smear above some 90 C. Controller c6 has no detection: noise and a warm lip, no danger. Not needed, but possible: slippery tape (UHMW-PE) on the lip, a quarter of the heat (estimate); decided against on 23 December.
- **Fingers** (`calc_ring.fingers`): seam 3.0 mm at rest. 50 N away from the wheel open it to 13 mm over the top and 14 mm at front and rear, where the panel's wall stops the ring; a flat hand of 50 N, half of it sideways, to 8 ... 14 mm.
  Elsewhere it opens by less than 2 mm, the joints not at all. An 8 mm finger gets at most 26 N, a 12 mm one 47 N (limit usually named: 140 N, ISO/TS 15066, not read in the standard itself). The tread runs along the seam, never into it.
  A stiffer rim would be worse for fingers. Sentence for people: safety page of `guide.py`.
- It comes in to |y| 54.3 at r 257, 52.5 at r 268, 50.3 at r 284 (cold, worst at 172 to 184 deg, elsewhere 1 to 2 mm less). Belt panels and drawer faces stand at 48.7 from r 250 on; only their thin printed lips over the seam are touched
  and fold away with some 10 N each.
- Allowed strain 2.5 %, half of what HP bends its test bars to. The fatigue value (41 MPa at 100 loads) is a line extended beyond its tests: bench test in `cad/PRINTING.md`.
- Fall on both wheels, tumbled: ring undamaged up to 0.06 m; above that segments are lost and nothing else of it, up to 0.22 m (0.6 kN on the plate's edge). The metal stays 34 mm off the ground.
- Why not metal: with shims pan and deck get 0.35 and 0.78 of the asked 1.0 when upright; a slotted metal rim still takes 435 N and needs its corners shaped. A cut-back rim opens the seam to the eye.
- How often (1,000 landings drawn at random, **assumed, not measured**; stiff rim as it was): upright within 30 deg 53 over 0.3 kN, 6 over 0.5, 0 over 0.7; any pitch 126, 73, 27.

**Loads the body must bear from the wheel** (hub, both sides of the frame): 11.0 kN / 6.31 kN / 674 N m (35.7 kg from 0.22 m) and 9.34 kN / 7.22 kN / 600 N m (39.7 kg from 0.20 m), and 170 N from the printed rim on the end of a side plate or its arch (700 N on the old metal rim).
On both wheels at once: 5.0 kN straight up at each hub (5.2 with cargo), at |y| 90 to 109, 36 g on the body for 12 ms.

**Why things are as they are**
- 0.22 m, no longer 0.29: the old number stood on a guessed give of the frame. The new one takes the frame as rigid, the hardest case, so no change of the body can make it wrong. The static rating
  of the inner bearings sets it (1.01), then the straps of the disc (1.01 for 1,000 landings). Do not make parts heavier to raise it: the limit of 35.7 kg is used up.
- Rubber strip on the edge ring (`stop_strip`, 1 mm TPU): in a tilted landing the wheel's edge comes 8.7 mm inward and the seam is 3 mm wide, so it meets the rim of the plate as soon as the body is
  pitched by some 5 deg. Opposite stands the printed rim now, so nothing of metal meets there any more. The strip keeps the edge ring from cutting into it; it is a guard: `calc_wheel.py` does without its help.
- Arms must be stowed in a hard landing; beside a bent wheel their tips have no room (`calc_room.py` prints it for information).
- The side blow (LC3, 400 N with 268 N of weight) is asked 0.5 mm instead of 1.0: the tyre's friction cannot give so much force.
- Landing upright on the shoulder rib loads both hubs, every other landing one. The check must do both.

**Falls on both wheels with the body tumbled: the metal cure that was not taken** (model of two wheels, body and tread, nothing designed)
The rims of the side plates (r 287) stand 10 mm behind the crown (r 297). From 0.22 m the tread sinks 15 mm. With the body upright the flat belly is down, so it only matters from a pitch of some 35 deg on.
Decided on 22 December: no metal. With the printed rim a tumbled robot stands 0.06 m without damage (`cad/README.md`). Whoever wants more starts from curve D: ribs under the crown pad that buckle, crown 3 mm higher (radius 300).
| force of one wheel in kN at mm of travel | 3 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 |
|---|---|---|---|---|---|---|---|---|---|
| today | 0.4 | 1.1 | 1.6 | 2.0 | 2.5 | 3.0 | 3.5 | 4.1 | 4.6 |
| A: ribs that work from 7.2 mm on, law 2.4 kept to 2,180 N | 0.4 | 1.1 | 1.6 | 2.0 | 6.8 | 10.6 | | | |
| D: ribs from 4.7 mm on, crown 3 mm higher | 0.4 | 1.5 | 3.5 | 4.8 | 5.9 | 6.9 | 7.9 | 8.8 | 9.8 |

A allows 0.08 m (11.0 kN per wheel, 50 g). D allows 0.15 m (8.1 kN, 39 g), 0.18 m (9.6 kN, 47 g) or 0.22 m (11.7 kN, 57 g); today's tread gives 36 g. One more mm of travel saves about 2 kN and 8 to 10 g.
D changes the tread's law above 1,000 N on flat ground and above some 400 N on edges: every counted run would have to be repeated. A rubber strip on the rims instead gives about 100 g or more: no.

**Edge, once: 900 N instead of 820** (23 December; wheel and the tread's law are unchanged, `calc_wheel.py` runs with 900: 111 checks, 0 below)
- What holds it: neither bond nor screws nor shell (28 of 54 MPa), but the rubber left between edge and skin: 0.9 mm by the law of `tyre.py`, 0.7 asked. That law comes from a too soft contact; the harder one leaves 1.0 to 1.4 mm.
- Condition: every side pad presses back with 560 to 890 N at 3.0 mm on the test stand (`cad/README.md`, "The tyre"). With 495 N, the old mark, a stone as sharp as R 2 leaves just 0.7 mm. Not tested: 820 N.
- Not covered: rubber warmer than 25 C (softer, not looked up), tearing at the bonded foot of the rib (bench test). Controller c6 still judges with 820.
- Hidden stone edge of 18 mm, 30 deg askew, 8 to 10 runs each with controller c6rc4: 0.8 m/s 683 to 748 N, 0.9 m/s 669 to 708, 1.0 m/s 864 to 995. The jump is a second hit: the robot hops on the first wheel's blow
  (some 680 N) and the second wheel comes down on the edge. The speed at which that happens depends on the angle; control found up to 1,020 N at shallow angles with 0.7 m/s, hence 0.5 m/s on unknown ground.
- Other treads in the same runs at 1.0 m/s, largest N: rubber a quarter softer 788 (its limit falls faster), 1 mm more rubber 896, a third harder 879 (2 runs; a harder landing: the bearings have no reserve). Any of them voids
  every counted run.

**Traps**
- `mk3/out/pad_on_edge.json` (shape of the pressed tread, for the film) is made by `python3 mk3/cad/pad_shapes.py`, which needs CalculiX (6 minutes on 4 cores). The table goes up to 2,200 N on flat ground since 23 December (`mk3/cad/pad_shapes.py`, for the film; the limits of use below are unchanged), edges up to 600 N: never stretch the
  last shape, add a load in `LOADS` instead. After a change of the tread it has to run again.
- Limits of the tyre: edge 900 N once (with tested pads, else 820), 600 N repeated; flat 2,180 N once, 1,440 N repeated. 0.29 m for the drop, 540, 838 and 1,148 N are older numbers: void.

**Open, only a real part can answer:** bending test of the shell's material before long use (`out/wheel_coupon.stl`, how: `cad/README.md`); tyre pressed on a scale against the table in `cad/README.md`.
