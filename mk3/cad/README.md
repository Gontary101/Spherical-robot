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
- Mass (rotating + snout) <= 5.35 kg per wheel. Must survive LC6 on any point of the outline.
- Nothing between |y| 65 and 68 except snout flange, screw heads and hub parts within r < 75.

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
