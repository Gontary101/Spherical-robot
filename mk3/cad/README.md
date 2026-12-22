# Mk3 build CAD: contract between modules

Goal: a robot one person can really build. Every part is either bought (real part number, supplier, price, real geometry,
datasheet dimensions) or made by an ordinary service (laser/waterjet + tapping, CNC turning/milling, bending, FDM/SLS
printing, thermoforming). Every connection is a real fastener, thread, press fit, bond or clip. As few different parts,
screws and tools as possible: that is the design goal after strength. No decoration parts.

Files: `base.py` (kernel: Part, Joint, ISO fasteners; RS04 actuator model), `iface.py` (the only shared numbers, keep-outs,
load cases), `assemble.py`, `checks.py`, and one file per module: `wheel.py`, `body.py`, `arm.py`.

    python mk3/cad/assemble.py wheel      # masses, counts
    python mk3/cad/checks.py wheel        # interference, joints, floating parts, envelope: must end with 0 problems

Each module: `build() -> dict(parts, joints, links, cutouts)`. `Part.body` is the kinematic body: base, wheelL, wheelR,
armF, armR, tipF, tipR, mast. `Part.kind`: custom | cots | fastener | consumable. `Part.rho` is a density key of
`base.RHO` (custom parts), `Part.mass` in kg for bought parts. `Part.spec` needs, for custom parts: `material`, `process`,
`finish`, `qty_note` if useful; for bought parts: `pn`, `supplier`, `price` (USD each), `url`, `verified` (True only if you
checked the dimensions on a datasheet or vendor page), `source`. `Joint`: see `cad/build/lib.py`; examples in
`cad/build/{spine,yoke,tyre}.py`. `links`: (a, b, how) for threads, press fits, bonds, bearings on seats, clips, zip ties: pairs that may touch or overlap
without a Joint. `cutouts`: {part of another module: [solids]}. `Joint.step`: short name of the assembly step.
Left/right and front/rear copies: same geometry wherever possible, so one drawing serves both (names end in _L/_R or _F/_R).

Packing: the space inside the ball is used on purpose. Batteries low in the wheel bowls, power electronics and
computer above them around the hub, cargo in the belly drawers and the rear bay, arms in their own slots; what sits next to each other follows the same curves, gaps are even (3 ... 6 mm between
stationary parts), cables run in modelled channels, heat goes into the plates. What fills a space must do a job and be worth its mass: no empty box, no
filler, no foam to hide a gap. `packing.py` measures what the space
is used for: parts, gaps under 24 mm, cargo, unused (target: unused <= 55 %, cargo >= 4.6 l).

Budget: whole robot <= 35 kg without cargo (the load cases in iface.py use that), no cost limit (decision of the owner; the parts list states the honest total, about US$ 13200 to 14900 with made parts at estimated one-off prices), centre of mass at least 20 mm below the axle with the arms stowed, 15 mm with a loaded bay
(>= 12 mm is the requirement: that is what makes the ball right itself, so the upper half has to stay light).

Limit of use: 4 kg of cargo in the whole robot, of that at most 2 kg in each belly drawer and 2 kg in the rear bay. The load cases and the centre of mass hold for that;
a label in each drawer and under the lid of the bay says so.

To measure before the first arm actuator is built in: the safety of the side plates rests on the output bearing of the RS04 taking the arm's tilting moment, up to 49 N m in LC7 and 57 N m in
LC7b if it is stiff. The vendor states neither its type nor its stiffness, play or load rating; his STEP shows one 61810 deep-groove bearing. calc_plate.py therefore calculates with an assumption
(3 mrad of play to each side, then 10 kN m/rad; Hertz contacts of a 61810 give about half of that tilt). The proof itself (plate alone, no trunnion) does not cover a softer bearing.
- Clamp the housing, screw a stiff bar (steel tube 40 x 40 x 3) across the output. Press on it parallel to the output's axis, 400 mm from it, first one way, then the other. Dial gauge on the bar 200 mm
  from the axis, reading parallel to it; what counts is the difference between the two readings. The bar's own bending is below 0.1 mm of it.
- 10 N (4 N m): at most 1.4 mm. That is the play.
- 150 N (60 N m): assumed and allowed 3.6 mm; from 6.1 mm on the arm's tube would touch the press nut of a pack screw, with the arm straight down at peak torque (LC5). With both marks kept, 0.62 mm is left there.
- Unload, then 10 N again: the same reading as before, and the output turns by hand without roughness. Otherwise the balls have left dents: do not use this actuator.
- This shows that the bearing stands the moment. It does not prove its load rating for all of LC7: calc_arm.py gives a factor of only about 1.1 there with the lowest rating listed for a 61810 (4.15 kN).
  Ask the vendor for the type of the bearing.

## wheel.py (bodies wheelL, wheelR; on the base: actuator, snout)
- RS04 `drive_L/R` at y = +-35, front face bolted flat to the inside of the plate (y 60) with 10 x M4 on PCD 106 from outside
  (countersunk: the snout flange covers them), output face at y = 60.5.
- Full-floating hub, so the actuator sees torque only: a stationary snout (7075) bolted to the plate, two 6910-2RS
  (50 x 72 x 12) as wide apart as fits, seal, hub shell with spoke flanges, and a drive shaft from the actuator output
  (9 x M5, 3 dowels) through the snout to the hub's outer end.
- Each wheel is a treaded hemisphere on the outline `S.wheel_profile()`: crown r 297 at |y| 68 ... 104, then the sphere
  R_SPHERE = 314.7 about the robot's centre. That outline is what makes the robot stand up by itself, so the tread tops must lie
  on it (run-out <= 0.5 mm radial). It is an open bowl: one disc (or spokes) from the outer end of the hub, |y| >= 150, to a stiff
  shell that reaches inward to |y| 68 with a stiffening edge; replaceable rubber chevron blocks with about 20 mm of compliant section
  under the crown; smooth cap with a white ring inside r = CAP_R, with an EPP crush core.
- The bowl belongs to the body: keep out of `iface.pod_envelope(side, BOWL_GAP)`, also deflected under the load cases. The disc has
  openings so that a tool reaches the five snout screws, and the wheel leaves axially over the equipment.
- Mass (rotating + snout) <= 5.39 kg per wheel. Must survive LC6 on any point of the outline.
- Nothing between |y| 65 and 68 except snout flange, screw heads and hub parts within r < 75.

### Limits of the wheel, and two criteria that were changed
- **Drop on any point of the wheel, no yield in the load path: 0.29 m with the empty robot (35 kg), 0.25 m with 4 kg of cargo** (calculated first yield 0.297 and 0.255 m).
  The static rating of the inner bearings sets it.
- **Do not drive along a kerb edge on the shoulder**; crossing one is fine. Stairs and kerbs on the crown: next section. All limits of use with their numbers: PRINTING.md.
- **Fatigue on the shoulder** (415 N, 5 % of the way, 1.15 on stress is asked). Both results for the same 20.4 MPa at the fillet:

  | after | PA11's own tests, 1.57 on stress: **valid** | line for sharply notched PA12: earlier criterion |
  |---|---|---|
  | 5,000 km | 1.39 | 1.04 |
  | 20,000 km | 1.28 | **0.96** |

  The criterion was changed after the shell had been drawn. Reason: the shell became PA11, and the PA12 line belongs to another material. The new line rests on nine smooth bars
  only; the turns asked for (540,000) lie inside the range they were tested in (2e5 to 1e6). The 1.57 stands for the few bars, surface and moisture. A larger fillet would lower the
  stress, but it makes the shell stiffer, and the bearings would then limit the drop to less than 0.29 m. Hence the bending test below.
- **Strength at 1500 N on any point:** 1.5 is asked. The shell has **1.22** on its plain strength (44 MPa at one fillet, strength 54) and **1.55** on 1.27 times the strength; the second
  is the row that is checked. The 1.27 is the FKM guideline's factor for a stress peak at a notch of a ductile material, sqrt(E x 5 % strain / strength) = sqrt(1750 x 0.05 / 54).

Bending test of the shell's material, before the wheels are driven for long. Order three `mk3/out/wheel_coupon.stl` with the segments: same batch, PA11, standing upright (the weaker
direction). Measure the thickness t of the waist and bend it over a round of radius 27 t (32 mm for 1.2 mm): the surface then stretches 1.8 %, that is 32 MPa = 1.57 x 20.4. Clamp one end,
let a crank lay the strip on the round and let it go straight again, 540,000 times at not more than two per second (three days). Pass: **all three** survive without a crack under
a magnifier. One breaks: the shoulder counts as not proven; keep the wheels to 5,000 km and look at the inner fillets beside the disc every 500 km.

### Crown pad on the edge of a stair
On an edge only two or three cells of the pad carry, so it is about three times softer than on flat ground, and the wheel then stands on the folded pad.
**Limits per wheel on an edge: 820 N once, 540 N for 20,000 steps, 700 N about 90 times.** The pad does not set them, the printed shell behind it does.

| compression, mm | 1.25 | 2.8 | 4.4 | 5.9 | 8.3 | 10.0 | 10.8 | 11.1 | 11.2 | 11.7 |
|---|---|---|---|---|---|---|---|---|---|---|
| load, N | 30 | 58 | 80 | 99 | 124 | about 150 | 302 | 468 | 540 | 820 |

- Origin: up to 8.3 mm finite elements (plane strain, large deflection, 90 deg nosing pointing at the axle; R 3, 4 and 5 mm give the same curve),
  `wheel_crown.py`. From about 9 mm the walls of the cells touch; that part is a hand calculation of the folded stack (solid at 10.0 mm by its geometry, then a line contact
  on 12 mm of rubber), good to about 1 mm. Quasi-static: in a few milliseconds the rubber may be up to 1.5 times stiffer (assumed).
- Shell: 0.0506 MPa per N with the pad folded. The turns rest on nine smooth bars of MJF PA11 (Blakis, Kajtaz 2024: 2e5 to 1e6 cycles) with a factor of 1.57 for the few bars,
  surface and moisture and 1.15 on top. Below 1e5 cycles that line is extrapolated.
- **Open:** the pad stretches up to 37 %. At a flaw of 0.1 mm that is 0.9 kJ/m2 of tearing energy; moulded TPU grows a crack by less than 1 nm per cycle below 1.0 kJ/m2
  (Scetta et al., Polymer Testing 97 (2021) 107140). Printed TPU is not tested, and the margin is small. Hence the test:

Bench test of a pad, before the robot climbs its first stair. A steel bar with an edge of 90 deg rounded to R 5, longer than the pad is wide, parallel to the axle; one crown pad
in a spare shell segment, the segment on a wooden saddle cut to R 253; a press or drill stand with a bathroom scale under it and a caliper between tread and seat; 20 to 25 C.

1. Press slowly (about 10 mm per minute) on the middle of the pad and read the force: at 3 mm **61 N (49 ... 73)**, at 6 mm **100 N (80 ... 120)**, at 9 mm **132 N (106 ... 158)**.
   Too soft: too few lines in the walls of the cells. Too stiff: walls too thick, or fused to each other.
2. Same pad, 20,000 strokes from 0 to 11 mm at one per second or slower, so that it stays cold (six hours; the crank of a wiper motor does it). Stop at 100, 1,000 and 5,000 to look.
3. Pass: no crack longer than 1 mm in any wall or fillet under a magnifier, and the force at 6 mm has dropped by less than 20 %. A pad that fails is replaced by one with thicker walls
   (`wheel.CELL`), and the curve above must be calculated again.

## arm.py (bodies armF, armR, tipF, tipR; on the base: actuators, standoffs, trunnions)
- RS04 at `ARM_C`, front one outputs toward +y (output face y 34.5), held by its REAR 10 x M4 through a stand-off ring to the
  far plate (plate_R for the front arm). Arm in the strip |y| 35 ... 57, full width <= 32 mm where it passes the drive
  actuator (its axis passes 80 mm from the wheel axle when stowed). A trunnion bearing in the near plate takes the overhang.
- Arm 400 mm pivot to tip axle. Front tip: two 80 x 24 mm skate wheels at y = +46 and -20 on one axle, each on two one-way
  clutch bearings (CSK8, 608 envelope): they roll forward and lock backward. Rear tip: two ~80 mm omni-wheels at y = -46, +20,
  load >= 15 kg each, free. Same arm part for both if possible.
- Hard stops at STOW and MIN angles (rubber), a stow latch if gravity / friction does not hold it, cable-free.
- Travel MIN_DEG -90 ... STOW 154.4 deg from +x (front; rear mirrored). The arms cross while unfolding, front one leading.
- `sweep.py`: clearance over the whole travel against everything stationary, wheels and each other.

## body.py (bodies base, mast)
- Plates `plate_L`, `plate_R` (6061-T6, 5 mm, |y| 60 ... 65) and the spacers / cross plates that make a stiff box; belly skid at
  z = -181.
- Batteries, in the bowls: two identical crescent packs, 13S3P each (39 cells 21700 5 Ah, axes along y, on arcs around the axle,
  lowest rows first: mean z about -193), bolted to the outer face of the plates inside `iface.pod_envelope()`. 1404 Wh together,
  each with its own BMS, fuse and connector, so one pack alone brings the robot home. Charged through a port on the belt.
- Upper halves of the bowls: whatever is best near the outside of the plate (heat into the plate): DC-DC converters, contactor,
  pre-charge, brake chopper, fuses, wireless E-stop receiver, loudspeaker, routers. Ring-shaped arrangement around the hub, same radii left
  and right.
- Belly (|y| < 60, z -169 ... -94, |x| < 150): the electronics drawer: Jetson Orin NX 16 GB and carrier, CAN interfaces, IMU, network switch,
  on one tray that comes out through the front with one blind-mate connector.
- Belt: the stationary skin between the hemispheres, at BELT_R = 287, 10 mm inside the tread tops. Rigid parts only: flexible flaps
  would have to rub on moving parts. Plate rims with a warm-white LED line at |y| 59.5 ... 65 from -36 deg over the top to 216 deg,
  front and rear panels (polar -36 ... +33 deg) with camera window and headlights that leave the arm strip |y| 35 ... 57 open; the
  top (33 ... 147 deg) is open because the arms and tips sweep through it, so everything visible there must be tidy.
- Centre slab |y| < 33, |x| < 130, z 62 ... 225 between the arms: payload bay (about 2 x 1 l beside the mast column |x| < 25) with a lid that
  the user opens by hand, 48 V / 24 V / Ethernet socket and a mounting rail; E-stop button reachable from above.
- Mast (body mast): tube sliding 120 mm in two bushings, rack and servo pinion, Livox Mid-360 upside down, optical centre z = 256
  down and 376 up; when down it must be inside R_BODY. The tips pass over it at z >= 314.
- RealSense D435i, vertical, front (x ~ 245, z 10 ... 100, looking +x, tilted down as useful) and the same at the rear.
- Handle / antennas only if they earn their place.
- Keep out of the arm actuators, arm sweep and drive actuators (`iface.keepouts()`).

## Load cases
`iface.LOADS`. Safety factor >= 1.5 on yield (fatigue: 1 g rotating bending, infinite life), bearings L10 >= 5000 h at 2 m/s,
bolted joints: no slip at the load case with dry friction 0.15. Hand calculations go in `calc_<module>.py`, which prints a table
(case, part, stress or load, allowable, SF) and exits non-zero if any SF is too low.
