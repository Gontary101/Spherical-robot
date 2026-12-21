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

Budget: whole robot <= 27 kg, <= US$ 5000 in parts, centre of mass >= 18 mm below the axle with the arms stowed
(requirement: that is what makes the ball right itself).

## wheel.py (bodies wheelL, wheelR; on the base: actuator, snout)
- RS04 `drive_L/R` at y = +-35, front face bolted flat to the inside of the plate (y 60) with 10 x M4 on PCD 106 from outside
  (countersunk: the snout flange covers them), output face at y = 60.5.
- Full-floating hub, so the actuator sees torque only: a stationary snout (7075) bolted to the plate, two 6910-2RS
  (50 x 72 x 12) as wide apart as fits, seal, hub shell with two spoke flanges, and a drive shaft from the actuator output
  (9 x M5, 3 dowels) through the snout to the hub's outer end.
- 36 spokes laced to an 80 mm 406 rim (centre plane y = 122), 20 x 4.0 tyre (98-406), tube, rim tape, valve.
- Clear dome (thermoformed polycarbonate): spherical cap, base radius 275 at y = 176, pole at y = 320 (spec.py). It overhangs
  the tyre sidewall by >= 5 mm, turns with the wheel, must survive LC6, come off with few screws (to inflate the tyre), and
  carries a replaceable TPU bead on its edge. Support it from hub and rim (light spider / ring).
- Nothing between |y| 65 and 73 except snout flange, screw heads and hub parts within r < 75.

## arm.py (bodies armF, armR, tipF, tipR; on the base: actuators, standoffs, trunnions)
- RS04 at `ARM_C`, front one outputs toward +y (output face y 34.5), held by its REAR 10 x M4 through a stand-off ring to the
  far plate (plate_R for the front arm). Arm in the strip |y| 35 ... 57, full width <= 32 mm where it passes the drive
  actuator (its axis passes 80 mm from the wheel axle when stowed). A trunnion bearing in the near plate takes the overhang.
- Arm 400 mm pivot to tip axle. Front tip: two 80 x 24 mm skate wheels at y = +46 and -20 on one axle, each on two one-way
  clutch bearings (CSK8, 608 envelope): they roll forward and lock backward. Rear tip: two ~80 mm omni-wheels at y = -46, +20,
  load >= 15 kg each, free. Same arm part for both if possible.
- Hard stops at STOW and MIN angles (rubber), a stow latch if gravity / friction does not hold it, cable-free.
- Travel MIN_DEG -75 ... STOW 154.4 deg from +x (front; rear mirrored). The arms cross while unfolding, front one leading.
- `sweep.py`: clearance over the whole travel against everything stationary, wheels and each other.

## body.py (bodies base, mast)
- Plates `plate_L`, `plate_R` (6061-T6, 5 mm, |y| 60 ... 65) and the spacers / cross plates that make a stiff box; belly skid at
  z = -181.
- Battery: 48 V 13S5P 17.5 Ah Hailong-type pack in its lockable dock (367 x 90 x 111), below the drive actuators (z -66 ...
  -181), comes out without tools; charge port, main switch / fuse, pre-charge, DC-DC, E-stop (button reachable from above
  and a wireless relay), motor bus wiring, CAN.
- Centre slab |y| < 33, |x| < 130, z 62 ... 225 between the arms: a sealed electronics box with the Jetson Orin NX 16 GB and
  carrier, CAN interfaces, IMU, DC-DC, network. The mast column (|x| < 25) goes through it.
- Mast (body mast): tube sliding 120 mm in two bushings, rack and servo pinion, Livox Mid-360 upside down, optical centre z = 256
  down and 376 up; when down it must be inside R_BODY. The tips pass over it at z >= 314.
- RealSense D435i, vertical, front (x ~ 245, z 10 ... 100, looking +x, tilted down as useful) and the same at the rear.
- Lights / handle / antennas only if they earn their place.
- Keep out of the arm actuators, arm sweep and drive actuators (`iface.keepouts()`).

## Load cases
`iface.LOADS`. Safety factor >= 1.5 on yield (fatigue: 1 g rotating bending, infinite life), bearings L10 >= 5000 h at 2 m/s,
bolted joints: no slip at the load case with dry friction 0.15. Hand calculations go in `calc_<module>.py`, which prints a table
(case, part, stress or load, allowable, SF) and exits non-zero if any SF is too low.
