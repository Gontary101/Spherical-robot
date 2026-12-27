# Mk3 build CAD: contract between modules

Goal: a robot one person can really build. Every part is either bought (real part number, supplier, price, real geometry,
datasheet dimensions) or made by an ordinary service (laser/waterjet + tapping, CNC turning/milling, bending, FDM/SLS
printing, thermoforming). Every connection is a real fastener, thread, press fit, bond or clip. As few different parts,
screws and tools as possible: that is the design goal after strength. No decoration parts.

[Electrical limits and trace replay](POWER.md) cover the low-charge design peak and the motor branch budgets. The current design exceeds both the aggregate and branch budgets at the unrestricted climbing peak.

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

Budget: whole robot <= 35.7 kg without cargo (the load cases in iface.py use that), no cost limit (decision of the owner; the parts list states the honest total, about US$ 13200 to 14900 with made parts at estimated one-off prices), centre of mass at least 20 mm below the axle with the arms stowed, 15 mm with a loaded bay
(>= 12 mm is the requirement: that is what makes the ball right itself, so the upper half has to stay light).

Limit of use: 4 kg of cargo in the whole robot, of that at most 1.5 kg in each belly drawer and 1 kg in the rear bay. The load cases and the centre of mass hold for that;
a label in each drawer and under the lid of the bay says so. Drop: 0.22 m empty, 0.20 m with 4 kg, on one wheel or both, at every pitch of the body. What is in the robot feels 40 to 60 times its weight then,
because frame and module swing: `calc_landing.py` follows the blow in time, `calc_modules.py` judges every part above 50 g with it (battery 1.5 against yield, the rest 1.15).

To measure before the first arm actuator is built in: the safety of the side plates rests on the output bearing of the RS04 taking the arm's tilting moment, up to 55 N m in LC7b and 77 N m in the
hardest simulated landings (LC8) if it is stiff. The vendor states neither its type nor its stiffness, play or load rating; his STEP shows one 61810 deep-groove bearing. calc_plate.py therefore calculates with an assumption
(3 mrad of play to each side, then 10 kN m/rad; Hertz contacts of a 61810 give about half of that tilt). The proof itself (plate alone, no trunnion) does not cover a softer bearing.
- Clamp the housing, screw a stiff bar (steel tube 40 x 40 x 3) across the output. Press on it parallel to the output's axis, 400 mm from it, first one way, then the other. Dial gauge on the bar 200 mm
  from the axis, reading parallel to it; what counts is the difference between the two readings. The bar's own bending is below 0.1 mm of it.
- 10 N (4 N m): at most 1.4 mm. That is the play.
- 200 N (80 N m): assumed and allowed 4.4 mm. calc_plate.py prints from which reading on the arm's tube would touch something, and what is left with both marks kept.
- Unload, then 10 N again: the same reading as before, and the output turns by hand without roughness. Otherwise the balls have left dents: do not use this actuator.
- This shows that the bearing stands the moment. It does not prove its load rating for all of LC7: calc_arm.py gives a factor of only about 1.1 there with the lowest rating listed for a 61810 (4.15 kN).
  Ask the vendor for the type of the bearing.

To test before the robot climbs its first stair: one rear omni-wheel with the rollers of our own, alone on its shaft. All three confirm a calculation (calc_arm.py, "omni-wheel, one alone"), nothing is measured yet.
- One spare roller: press the sleeve out of the tread. It must hold 1,650 N (5 MPa in the bond).
- Under a press, on the middle of a roller and then with the wheel turned 10 deg: 1,000 N once, 5 s. Afterwards every roller turns by hand, no pin is bent (roll it on a glass plate), no slot is opened.
- 350 N while a plate is drawn away under it along the wheel's axle, 100 mm, ten times: it rolls and does not rub; the pull stays below 35 N. Then some km on concrete, look at the tread every km. Wear is not calculated.

To ask the maker of the RS04 (his data sheet and STEP file do not say it; until he answers the calculations use the assumption in brackets):
1. Rear face, 10 x M4 on 106 mm: may the actuator be held by it, and what tilting moment, side force and axial force does it carry for a short time (landing: 474 N m, 5.4 kN, 3.0 kN) and for good?
2. Which alloy and process is the housing, with what yield strength (die-cast, 140 MPa), and how deep are the rear M4 threads (5.5 mm carry), with what torque (2.3 N m)?
3. Which grade are the twelve M2.5 of the front cover, tightened how far (8.8)? If A2-70: factor about 0.9 in the hardest landing, change them for 12.9.
4. Type, basic static and dynamic load rating and play of the output bearing (deep-groove 61810, 4.15 kN, 3 mrad).
5. What torque may go through gear and output for 5 to 10 ms, again and again and once, when a blow from outside also has to turn the rotor (130 and 154 N m; the data sheet only gives 120 N m of peak torque)?
   And what tilting moment for the same time (78 N m again and again, 157 N m once; on a 61810 that is about its static rating of 4.15 kN)?

## wheel.py (bodies wheelL, wheelR; on the base: actuator, snout)
- The RS04 drive at |y| = 35 has its front face at 60 mm and output at 60.5 mm.
  Five countersunk M4s fasten the housing to the plate. Five more M4s clamp
  the stationary 7075 spindle through the plate into that housing. Both sets
  use a 106 mm pitch circle. The [spindle screw calculation](SNOUT_THREADS.md)
  uses the nominal 5 mm of W5 engagement and the same housing strength
  at tightening and impact. Drop predictions below remain conditional on
  effective engagement, material, preload, and load sharing.
- The floating drive shaft connects the motor output (nine M5 screws and
  three dowels) to the outer end of the hub. The stationary spindle carries
  three sealed 6910 bearings (50 × 72 × 12 mm), an inner pair and an outer
  single bearing. The shaft is assumed to transmit only torque.
- Each wheel is a treaded hemisphere on the outline `S.wheel_profile()`: crown r 297 at |y| 68 ... 104, then the sphere
  R_SPHERE = 314.7 about the robot's centre. That outline is what makes the robot stand up by itself, so the tread tops must lie
  on it (run-out <= 0.5 mm radial). It is an open bowl: one disc (or spokes) from the outer end of the hub, |y| >= 150, to a stiff
  shell that reaches inward to |y| 68 with a stiffening edge; replaceable rubber chevron blocks with about 20 mm of compliant section
  under the crown; smooth cap with a white ring inside r = CAP_R, with an EPP crush core.
- The bowl belongs to the body: keep out of `iface.pod_envelope(side, BOWL_GAP)`, also deflected under the load cases. The disc has
  openings so that a tool reaches the five snout screws, and the wheel leaves axially over the equipment.
- Mass (rotating + snout) <= 5.46 kg per wheel. Must survive LC6 on any point of the outline.
- Nothing between |y| 65 and 68 except snout flange, screw heads and hub parts within r < 75.

### Limits of the wheel, and two criteria that were changed
- **Drop on any point of the wheel, no yield in the load path: 0.22 m with the empty robot (35.7 kg), 0.20 m with 4 kg of cargo; straps, rim and snout stand 1,000 such landings.** The static rating of the
  inner bearings sets it, then the straps of the disc. The number is worked out for a frame that does not give at all, the hardest landing there is, so no change to the frame can break it.
  **On both wheels, or nearly (axle less than 20 deg off level), only with the body upright within 30 deg,** as the robot holds it whenever it is awake: then the flat belly is down, 114 mm above the
  ground. **Tumbled further, or switched off:** the treads sink in by 15 mm from 0.22 m, the printed rims of the side plates stand 10 mm behind them and meet the ground from a pitch of about 35 deg on.
  Without any damage up to **0.06 m**; from higher up, to 0.22 m, segments of the rim stay bent or crack and are changed with a screwdriver, wheel off. The metal stays 34 mm off the ground, the frame gets at
  most 0.6 kN from the rim (`calc_ring.py`, elastic line of its section; what the skin of the belt panel and the face of a drawer stand: `handoff/body.md`).
  Such a level fall gives 6.3 kN under each tread, 5.0 kN at each hub and 36 g on the body for 12 ms (calculated); 6.4 and 5.2 kN with 4 kg of cargo from 0.20 m. A stiffer crown instead of this limit was looked at and rejected: `handoff/wheel.md`.
  Height of first yield:

  | stiffness of snout, bearings and frame at the point of contact | 35.7 kg | 39.7 kg |
  |---|---|---|
  | 35,000 N/mm, frame rigid, snout and bearings as calculated: **valid** | 0.226 m | 0.206 m |
  | 15,000 N/mm, about the frame as it is (from 35.3 kg by energy) | 0.237 m | 0.214 m |
  | 4,000 N/mm, assumed until 22 December (the same) | 0.291 m | 0.250 m |

  How often:
  - Straps, rim and snout: at most 449 MPa, from zero to full. 7075-T6 sheet stands 452 MPa 10,000 times on average (NACA TN 3631, table IV); a tenth of that is taken. A check in `calc_wheel.py`.
  - Bearings: every landing stays within the static rating (4200 MPa in the hardest contact, a dent of a ten-thousandth of the ball's diameter). That is below the pressure from which a
    dent grows each time (about 4900 MPa, estimate), but every landing meets another place, so the raceway slowly gets rougher. How fast is **not calculated**. With the reserve that is
    usual for shocks (1.5) the height would be 0.09 m, 0.08 m with cargo: up to there no trace is expected. After higher landings turn the wheels by hand now and then.
  - Printed shell: up to 14 % local strain at one fillet, of 25 % at break. How often **the same spot** bears that is **not calculated**; look at the spot after each hard landing.
  - What to look at after a fall from higher up: PRINTING.md, Service.

  Until then 0.29 m stood here. That was wrong: the frame's give had been guessed, not calculated. The arms must be stowed: beside a wheel that is bent so far their tips have no room.
- **In a hard tilted drop the inner edge of the wheel touches the rim of the side plate** as soon as the body is pitched by more than about 5 deg: at the ground
  the edge comes 8.7 mm inward (the wheel's own bending, even with a stiff frame), the seam is 3 mm wide. A stiff metal rim took 0.94 kN there, more than the ends of pan and deck bear. So the plate ends at r 246
  and **the rim is a printed ring that bends aside** (five segments of PA12 a side, web 1.5 mm, `calc_ring.py`): some 60 N all together, 0.17 kN allowed (`calc_drop.py` puts that on the frame).
  The wheel's edge ring carries a **rubber strip** (`stop_strip`, ten pieces, TPU 85A, 1 mm, 27 g per wheel) against it. In use nothing touches, with at least 1 mm to spare, 0.7 mm in a blow of 400 N from the side
  (`calc_room.py`, every solid against every solid, wheel and frame bent).
  - **A hand may pull the ring against the turning wheel.** That replaces "no contact at 50 N, 2.4 mm of seam": it touches from 14 to 37 N on, on rubber and round edges, and springs back. At 50 N it rubs with up to 36 N.
  - Friction in a landing (1.0 assumed): some 60 N at the edge for 9 ms, 17 N m on the drive.
  - Wear, estimated from TPU's abrasion: less than 0.001 mm per landing. Change a strip when it is cut, loose or thinner than 0.6 mm.
  - Held by three studs each that snap through the edge ring, and by 0.13 mm tape. To change one: wheel off, pull the strip off, clean the ring, press the new one in until all three studs click.
- **Do not drive along a kerb edge on the shoulder**; crossing one is fine. Stairs and kerbs on the crown: next section. All limits of use with their numbers: PRINTING.md.
- **Fatigue on the shoulder** (415 N, 5 % of the way, 1.15 on stress is asked). Both results for the same 20.4 MPa at the fillet:

  | after | PA11's own tests, 1.57 on stress: **valid** | line for sharply notched PA12: earlier criterion |
  |---|---|---|
  | 5,000 km | 1.39 | 1.04 |
  | 20,000 km | 1.28 | **0.96** |

  The criterion was changed after the shell had been drawn. Reason: the shell became PA11, and the PA12 line belongs to another material. The new line rests on nine smooth bars
  only; the turns asked for (540,000) lie inside the range they were tested in (2e5 to 1e6). The 1.57 stands for the few bars, surface and moisture. A larger fillet would lower the
  stress, but it makes the shell stiffer, and the bearings would then allow a smaller drop. Hence the bending test below.
- **Strength at 1500 N on any point:** 1.5 is asked. The shell has **1.22** on its plain strength (44 MPa at one fillet, strength 54) and **1.55** on 1.27 times the strength; the second
  is the row that is checked. The 1.27 is the FKM guideline's factor for a stress peak at a notch of a ductile material, sqrt(E x 5 % strain / strength) = sqrt(1750 x 0.05 / 54).

Bending test of the shell's material, before the wheels are driven for long. Order three `mk3/out/wheel_coupon.stl` with the segments: same batch, PA11, standing upright (the weaker
direction). Measure the thickness t of the waist and bend it over a round of radius 27 t (32 mm for 1.2 mm): the surface then stretches 1.8 %, that is 32 MPa = 1.57 x 20.4. Clamp one end,
let a crank lay the strip on the round and let it go straight again, 540,000 times at not more than two per second (three days). Pass: **all three** survive without a crack under
a magnifier. One breaks: the shoulder counts as not proven; keep the wheels to 5,000 km and look at the inner fillets beside the disc every 500 km.

### The tyre: load against compression, flat ground and edges
An upright wheel stands on its crown pad **and** on its side pads: they begin beside the crown, only 1.6 mm lower, and carry most of the load. (Before table 1 only the crown
pad had been counted: too soft on flat ground, and wrongly folded flat on an edge.) `tyre.py` computes the law from the finished solids: outline of crown pad, side pads and shell, the pads'
rubber, the bending of the printed shell. `calc_wheel.py` compares it with the tables of `sim/model.py` and fails above 10 % difference.

**Table 2**, N per wheel, best value and band; compression below the free crown (r 297). Calculated, not measured: test below.

| compression, mm | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| flat ground | 30 (27 ... 38) | 106 (94 ... 130) | 375 (335 ... 428) | 725 (666 ... 801) | 1129 (1053 ... 1220) | 1566 (1476 ... 1668) | 2024 (1936 ... 2140) |
| side pads' share, contact up to abs(y) | 0, 107 | 40 %, 109 | 76 %, 111 | 84 %, 112 | 87 %, 113 | 89 %, 114 | 90 %, 115 |
| straight edge, R 4 | 23 (21 ... 29) | 51 (45 ... 65) | 134 (113 ... 169) | 269 (226 ... 330) | 447 (378 ... 536) | 664 (573 ... 777) | 931 (832 ... 1059) |
| side pads' share, contact up to abs(y) | 0, 107 | 17 %, 110 | 57 %, 112 | 74 %, 114 | 82 %, 115 | 86 %, 117 | 89 %, 118 |

- At rest on one wheel with 172 N: 2.3 mm on flat ground, 3.3 mm on an edge. The shell's skin lies 6.0 mm below the crown and bends away under the load, so it does not reach the edge at 7 mm.
- Axle 0 / 15 / 30 / 50 mm behind the edge of a flat tread: 172 N at 2.63 / 2.35 / 2.28 / 2.27 mm, 400 N at 3.55 / 3.19 / 3.09 / 3.08 mm. From 30 mm on it is flat ground.
- **The side pads' outer rib (abs(y) 107 ... 119) is closed and printed solid.** With grooves up to the crown an edge found 107 N on a block and 10 N in a groove (3.1 mm); hollow blocks as in the
  rest of the pad give way at about 50 N. With the rib every angle of the wheel gives the same force within 1 %.
- Origin: crown pad `wheel_crown.py` (plane strain); side pad 3D finite elements of the real pad on a rigid shell, large deflection, no friction, up to 3.5 mm on an edge and 2 mm on flat
  ground; shell `wheel_fe.py`, linear. Shape of the pressed tread for the film: `pad_shapes.py`. The band is an assumption for the scatter of printed TPU 85A.
- Checked on 22 December with a harder contact in the finite elements (1000 instead of 60 N/mm3; the old one let the ground sink into the rubber): the wheel is 3 ... 8 % stiffer on flat ground
  and 4 ... 17 % on an edge between 2 and 7 mm. That lies inside the band but for 1 % at 7 mm on an edge, and the stress changes by less than 5 %, so table 2 and the limits stay.

**Limits per wheel, contact force itself (not smoothed over more than 3 ms):**

| wheel upright on | once | 20,000 times | what gives first |
|---|---|---|---|
| an edge (nosing, kerb) | 820 N | 600 N | the side pads' rubber |
| flat ground | 2180 N | 1440 N | the shell's corner beside the crown (strength; 1.15 on fatigue) |

Marks for the controller: 600 N again and again, 738 N (0.9 of the limit) for one hidden edge, 820 N never.
On an edge the rubber sets them, no longer the printed shell. The calculation also carries 900 N; that is reserve, no mark. At 900 N 0.9 mm of the side pads' 4.5 mm are left between edge and skin (0.7 asked: the pad's base alone; 820 N: 1.0 mm). The shell's corner beside the crown sees
28 MPa then (strength 54: factor 1.9, 1.3 asked) and 17 MPa at 600 N (31.6 allowed for 20,000 loads: factor 1.9; 1.15 is asked). Webs, disc, hub and bearings carry 2180 N at the same place.
900 N was calculated on 23 December (3D finite elements of the pad once more, 400 N/mm3 of contact, up to 3.1 mm of pressing; the last 0.3 to 0.5 mm are its curve drawn on). Rubber left at 900 N, by the force of the pad on the test stand at 3.0 mm:

| pad on the stand | stone edge of R 4 | sharper, R 2 (27 % less force) |
|---|---|---|
| 633 N, as calculated | 1.4 mm | 1.0 mm |
| 538 N | 1.2 mm | 0.8 mm |
| 475 N | 1.0 mm | 0.7 mm |

So 560 N on the stand is recommended (495 N is enough for the limit of 820 N). That keeps some reserve for a warm day, on which TPU is softer; how much softer has not been looked up. At the bonded corner of the rib the rubber is stretched by some 120 % (a corner in the
mesh, so only a hint): whether printed TPU tears there only the bench test can say.
At 600 N the rib is stretched by 27 %, 0.45 kJ/m2 at a flaw of 0.1 mm; moulded TPU grows a crack by less than 1 nm per load below 1.0 kJ/m2 (Scetta et al., Polymer Testing 97 (2021) 107140). Printed TPU
is not tested, hence the bench test. Upright on flat ground the corner sees 6.5 MPa at the daily 415 N: factor 3.1 after 20,000 km.

**Test of the first pads, before the others are printed.** The law depends on the print, so print one crown pad, one side pad and `mk3/out/wheel_pad_saddle.stl` (PLA, 4 walls, 40 % filling: the shell's
outside as a rigid stand; the rib of the side pad lies next to the crown's seat). Put **one** pad on it at a time, press it from above parallel to the axle's line with a drill stand or a press on a bathroom
scale, and read the way with a caliper from the first touch. Wait 10 s at each step; 20 to 25 C. Flat plate at least 80 x 60 mm; edge: a steel bar of 90 deg rounded to R 4, corner down.

| pad | on | mm from first touch: N, in brackets what passes |
|---|---|---|
| crown | flat plate | 2.0: 69 (62 ... 89); 3.5: 130 (117 ... 169); 5.0: 202 (182 ... 263) |
| crown | edge | 2.0: 44 (39 ... 57); 3.5: 68 (61 ... 88); 5.0: 88 (79 ... 114) |
| side, on its rib | flat plate | 0.5: 131 (98 ... 177); 1.0: 485 (364 ... 655); 1.3: 870 (652 ... 1170) |
| side, on its rib | edge | 1.0: 55 (41 ... 75); 2.0: 250 (188 ... 338); 3.0: 660 (495 ... 890; better 560) |

Too soft: too few lines in the cells' walls, or the rib is not solid. Too stiff: another TPU than 85A, or cells fused to each other. Do not print the rest before both pads pass; if only the hardness is off,
send the measured values into `tyre.CROWN` and `tyre.SIDE` and run `tyre.py` again.
**Recommended, not a condition: every one of the 20 side pads** once on the edge at 3.0 mm, 10 s, 20 to 25 C: 560 to 890 N, two minutes each. And one pad of each spool ten times to 3.6 mm (some 0.9 to 1.1 kN, a press, not a bathroom scale):
no crack longer than 1 mm at the foot of the rib, 3.0 mm again within 10 % of the first force.

Then the same edge on the rib, 20,000 strokes from 0 to 3 mm at one per second or slower (six hours; the crank of a wiper motor does it), a look at 100, 1,000 and 5,000. Pass: no crack longer than
1 mm under a magnifier and less than 20 % loss of force at 2 mm.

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
- **Short blows across the arm** (fall 703 of the stairs' simulation, calculated again like LC8 in 11 variants; one fall is the basis; calculated, not measured). Force on one tip, sum of its wheels, at 100 Hz in the
  simulation, for blows of 5 to 10 ms:
  | | again and again (at most once per run) | once (never on purpose) |
  |---|---|---|
  | sideways, along the robot's y | 260 N | 520 N |
  | across the arm in its plane, motor holds with 120 N m | 350 N | 420 N |
  | the same, motor holds with 60 N m or less | 480 N | 570 N |
  - Both at once on the inner wheel: side / 260 + (along and in-plane together) / 570 below 1. Lasting loads (15 Hz): 80 N front, 90 N rear sideways, 300 N in the plane.
  - Sideways the 61902 in the trunnion decides: 260 N are its static rating, 520 N twice that. Then the races get small dents: look at it afterwards (PRINTING.md, Service). The metal holds 188 N m at the root.
  - In the plane: the tube at its screw holes (130 N m), then the friction between hub and output flange (154 N m); after that three dowels carry, 3.6 times as much. What the RS04's gear stands for a few ms
    its maker does not say (question 5 below).
  - Fall 703 itself had 522 N sideways: above the limit.
- **LC8, a tip lands on a stair** (`calc_land.py`, `calc_arm.py`; calculated, not measured). The stairs' simulation gives the right speed and impulse of a landing but not its peak: its contact is a damper of
  6 ms, its arm rigid, its step 2 ms. `calc_land.py` takes its hardest landings again with the polyurethane as finite elements press it, tube and bearings that give, steps of 0.05 ms. The pulse is 5 to 7 ms
  long. The tread decides its height (calculated with 35 MPa, the stiff end; with 25 MPa a tenth less); the arm's give lowers it only when the stair is hit at an angle to the arm (a third at 20 deg).
  - Allowed: **600 N front, 570 N rear, along the arm at 100 Hz in the simulation**, or 0.39 and 0.31 m/s of the tip towards the surface it hits. The controller aims at 515 N.
  - First to go, front: the clutch bearing, when one wheel takes all (1.35 kN are its static rating), then the clutches' torque. Rear: the trunnion's 61902, when the inner wheel takes all: the omni-wheel stands
    1.8 mm lower on the gap between two of its rollers, and the two wheels are turned 30 deg against each other. So any force on the rear tip can be on one wheel. **The trunnion is the smallest reserve of the
    arm: 1.1 at the controller's 515 N, 1.0 asked (static rating, a dent and no break).**
  - Fatigue: 1,000 flights of 7 steps, 40,000 blows on the rear arm and 5,000 on the front one, every one as hard as the hardest: tube at its screw holes 1.8. Finite elements: tip housing 1.40 on yield, hub and tube over 3.
- **Rear omni-wheels: vendor's plates, rollers of our own** (`omni_roller` in `arm.py`, drawing in the release: polyurethane 86A cast on one through sleeve of CuSn8). The vendor's 50 lb (222 N) are the load
  above which his rubber rollers no longer turn: they bulge until they rub on the plates. One wheel can get 389 N (LC7) and 1.0 kN in a hard landing. No bought wheel of 80 x 24 mm carries more than 30 kg.
  - One wheel alone, 389 N again and again / 1.0 kN once: pin 6.4 / 2.5 on yield, sleeve 4.0 / 1.6, the ends of the tread move out 0.48 of the 0.70 mm they have, so the rollers turn.
  - Pins: hardened ground dowel pins 1/8 x 1 inch, ASME B18.8.2 (Kent / Lawson 93009, core HRC 47 to 58). Not those of the kit, their hardness is not stated.
  - Phase: the two wheels sit on one shaft, held by their M8. Turned 30 deg against each other they roll smoothly, one hands over to the other (jump of the vertical speed 0.1 of the rolling speed). In the same
    phase they would share the load on flat ground, but both would drop 1.8 mm into the gap six times per turn, with a jump of 0.6 of the rolling speed: at 0.5 m/s that is as hard as the landing limit. So: 30 deg.

## body.py (bodies base, mast)
- Plates `plate_L`, `plate_R` (6061-T6, 5 mm, |y| 60 ... 65, pockets on the inner face) and the bent sheets between them; belly skid at z = -181.
  Only pan, deck and the axle tie the plates. In a hard landing the plates shift by about 0.6 mm against each other in every direction, and a sheet that ties them beside the axle breaks, stiff or
  springy; a sheet on one plate alone lets the bays swing on it by 11 mm (all three were calculated with calc_drop.py). Nothing else may be fixed to both plates, and nothing heavy between them to one.
- **Mast box** (`mast_box`): stands on four lugs of the ring between the drives (8 x M4, `mast_screw`), moves with the axle and touches neither plate. It carries both bays and the mast.
  On the bench it comes from above over the ring; its screws are tightened, the four pin holes reamed 8 H7 through wall and lug, the pins pressed in, then the bays go on. The rods of the mast are to be the first to go in a fall on the head: guide block, box, lugs and ring
  are calculated with the 490 N that bend them.
  Its walls are doubled on the lugs (`lug_pad`, 4 bonded plates 52 x 29 x 2, drilled together with the wall).
  Bays and box move by up to 1 mm against pan, deck and plates in a hard landing: every cable from them to a plate keeps a loop of 10 mm, nothing is glued or tied across.
- **Axle** (`drive_ring`, called by wheel.py): a ring between the rear faces of the two drives, 10 x M4 on each, makes one stiff axle of them through both plates. Without it a hard tilted landing would
  lean the hub by 15 ... 25 mrad and overload the deck. The maker of the RS04 states no load for its rear face: calc_drop.py takes the housing as the weakest usual die-cast aluminium (140 MPa),
  the threads (6 mm deep) and the twelve M2.5 of the front cover from his STEP file. Read the grade on the heads of those M2.5 when the drives arrive: 8.8 or more is asked.
  - Built on the bench: both drives in an angle section, ring between them, 20 screws with 2.3 N m through the windows, connectors free in their notches. Measure the length over the two front faces;
    measure the plates' inner distance on the screwed frame without the drives; put in shims (`ring_shim`, 0.1 and 0.2 mm) until the axle is 0 ... 0.1 mm shorter than that distance.
  - No solid stop between the bearings: ring, housings, plates and sheets are a closed loop that does not pass the drives' output bearings. What stays of wrong length and heat (50 K) is in calc_drop.py.
  - With mast and bays on it the axle goes sideways onto the right half. Changing a drive: both wheels with their hubs off, left half off, then the axle comes out the same way and the rest is done on the bench; the deck stays (service.py).
- **Pan ends** retain the four reliefs and 1.5 mm stand-off. The pan screws and flanges carry load. The projecting sheet edges must stay free under load.
- **Deck candidate** is one machined 7075-T651 channel, ending with both rails at |x| 150. It has no bend reliefs or overhanging ears. The M4 screws at |x| 138, 120, 70 and the centre engage the rails directly. See PRINTING.md for build assumptions. Earlier strength, access and clearance numbers in this guide are historical until repeated on this geometry.
- **Printed rim candidate** keeps the 1.5 mm web and the 3 mm seam. Its through-arch nuts move to r 233.5. A tangent curve spreads bending from r 238 to 249. Six lower nuts per side have R1.3 fillets to clear the detents. The three rear nuts share a [continuous backing](../handoff/pre_render.md). See the [redesign study](../handoff/redesign.md) for strength and clearance failures. Rerun the wheel contact calculation after changing stiffness.
- **Arch** (`rim_arch`): square tube 15 x 15 x 1 on the outer face of each plate, 10 ... 170 deg. It holds the top of the rim, which stands free (the arms sweep the strip between the plates there):
  50 N at the worst place moved it by 5 mm, more than the seam; now see calc_drop.py.
- The plate that carries an arm is judged on the whole frame, where pan and deck give, for both arms (calc_drop.py). calc_plate.py holds the same plate rigidly at its screws, which makes the stress beside the
  deck's last screw too high; it prints those numbers, but does not judge them. The mesh there is as fine in both, and `calc_drop.py --finer` repeats the worst places with a finer one: at most 5 % more stress is allowed.
- **Rim** (`plate_rim_L0` ... `_L4`, `_R0` ... `_R4`): the plate ends at r 246, 2 mm outside its arch. What stands out to r 287 is printed: flange r 228 ... 238 under the end of the plate and under the arch, web 1.5 mm at
  |y| 60 ... 61.5, lip r 279 ... 287. In a hard tilted landing the wheel's edge pushes the lip in to |y| 50.3; the web bends, the frame feels 0.17 kN at most. So behind it nothing may stand: belt panels and drawer faces end at |y| 55.6,
  from r 250 on at 48.7, and a lip of 0.6 mm printed on their edge closes the seam to the eye but for 1.8 mm; it folds down when the rim comes. Lower ends at -39 and 219 deg, the outer face falls back by 2.6 mm from -26 to -36 deg.
  - Pieces meet at 25, 66, 114 and 155 deg with 1.2 mm between them. A precurved carbon arc, 1.5 mm radially by 2.9 mm axially, bridges them alongside the LED under the lip. Leave the PA12 wall continuous at both ends of the arc.
  - Change a piece: wheel off, plug of the light line apart (in the bowl), peel off the line and carbon arc together, the piece's own screws out (4 to 7 M3), slide it off outward. Belt panel, arm and body stay as they are: the panel's
    three screws go through the flange in metal bushes that stand in open slots. Fit the line and arc again with new 0.1 mm mounting tape under the lip.
  - **No hand on it:** it gives way under 50 N and touches the wheel. It says so itself, a crossed-out hand, engraved and painted white, on the inner face at 75 and 105 deg, where one looks when reaching in from above.
- **Light line**: 40 % of its light is the most it ever gets, 3.4 W per m: the printed rim leads its heat away badly and gets some 14 K warmer than the air. A resistor of 6.8 ohm, 3 W in the lead of each line sees to that, whatever
  the software asks for.
- **Lifting**: two climbing slings of 60 cm (EN 566, 22 kN), one at each side plate, pulled through themselves round the spoke at 90 deg just under the arch. They lie in the box of the charger, because on the robot the arms would catch them.
- **Battery retention candidate.** The four M4 × 12 lug screws now bear on the insulated metal tray. Use the preload, isolation, joint and screening requirements in [BATTERY.md](BATTERY.md).
- **Belt panels.** The PA12 shoulders, camera beds and sacrificial joints on the fixed stator cases require the inspections and tests in [BELT.md](BELT.md).
- Batteries, in the bowls: two identical crescent packs, 13S3P each (39 cells 21700 5 Ah, axes along y, on arcs around the axle,
  lowest rows first: mean z about -193), bolted to the outer face of the plates inside `iface.pod_envelope()`. 1404 Wh together,
  each with its own BMS, fuse and connector, so one pack alone brings the robot home. Charged through a port on the belt.
- Upper halves of the bowls: whatever is best near the outside of the plate (heat into the plate): DC-DC converters, contactor,
  pre-charge, brake chopper, fuses, wireless E-stop receiver, loudspeaker, routers. Ring-shaped arrangement around the hub, same radii left
  and right.
- Belly (|y| < 60, z -169 ... -94, |x| < 150): the electronics drawer: Jetson Orin NX 16 GB and carrier, CAN interfaces, IMU, network switch,
  on one tray that comes out through the front with one blind-mate connector.
- Belt: the stationary skin between the hemispheres, at BELT_R = 287, 10 mm inside the tread tops. Rigid parts only: flexible flaps
  would have to rub on moving parts. Plate rims with a warm-white LED line in a groove at |y| 60 ... 63 from -26 deg over the top to 206 deg, behind a 2 mm lip,
  front and rear panels (polar -36 ... +33 deg) with camera window and headlights that leave the arm strip |y| 35 ... 57 open; the
  top (33 ... 147 deg) is open because the arms and tips sweep through it, so everything visible there must be tidy.
- Centre slab |y| < 33, |x| < 130, z 62 ... 225 between the arms: payload bay (about 2 x 1 l beside the mast column |x| < 25) with a lid that
  the user opens by hand, 48 V / 24 V / Ethernet socket and a mounting rail; E-stop button reachable from above.
- Mast (body mast): tube sliding 120 mm in two bushings, rack and servo pinion, Livox Mid-360 upside down, optical centre z = 256
  down and 376 up; when down it must be inside R_BODY. The tips pass over it at z >= 314.
  - Its two rods are 7075-T6, 10 mm, hard anodised: a blow on the top of the raised head bends them elastically up to about 490 N and 21 mm (5 J; calc_body.py). It stays up on stairs, because localisation
    needs the LiDAR there. A sideways fall on the head faster than about 0.8 m/s bends the rods for good (by hand, with 15 kg of the robot behind the head: an estimate); in the measured falls it met the
    ground at 0.4 ... 1.6 m/s. Of 48 hard pushes in simulation (40 ... 120 N s, on 0 ... 12 deg) the head reaches the ground in 9, and 7 of these bend the rods; without the rods the head would go
    up to 76 mm (median 39) into the ground, so no rod that fits comes back from all of them. The rods are a spare part (US$ 11 each, two spare ones are in the parts list): two M4 at the LiDAR's bracket and one M4 at the rack for each, then out through the bushings.
  - Two sprung POM shoes in the guide block (`rod_pad`) take the play of the bushings out, about 5 N on each rod.
- RealSense D435i, vertical, front (x ~ 245, z 10 ... 100, looking +x, tilted down as useful) and the same at the rear.
- Handle / antennas only if they earn their place.
- Keep out of the arm actuators, arm sweep and drive actuators (`iface.keepouts()`).

## Load cases
`iface.LOADS`. Safety factor >= 1.5 on yield (fatigue: 1 g rotating bending, infinite life), bearings L10 >= 5000 h at 2 m/s,
bolted joints: no slip at the load case with dry friction 0.15. Hand calculations go in `calc_<module>.py`, which prints a table
(case, part, stress or load, allowable, SF) and exits non-zero if any SF is too low.
