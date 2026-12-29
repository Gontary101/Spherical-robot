# Printing the wheels

**Development and coupon studies only.** Shell and rim behaviour still need qualification. See [the current rim and deck evidence](../evidence/mechanics/#deck-rim-and-folding-interfaces). Run `python mk3/cad/wheel.py` from the repository root to generate the local STL and STEP files referenced below. These files are excluded from Git.

Printed parts of one wheel: 10 shell segments, 10 webs, 5 white rings, 10 crown pads, 10 side pads and 10 stop strips. The right wheel's pads are mirrored prints;
everything else is the same on both sides.

**The shell exists in two versions. The calculation of the robot is made for the first one. The filament version is a stopgap: do not drop it from more than
about 0.13 m, the height of a kerb.**

| | PA11 by a print service (multi jet fusion) | PA12 filament at home |
|---|---|---|
| drop on the shell, 35.7 kg | 0.22 m, no crack | **about 0.13 m: beyond that the bond between the layers can crack** |
| strength across the layers | 54 MPa, breaks at 25 % (HP data sheet) | 27 MPa, **assumed**: test every batch |
| smallest gap to the bowl's equipment (at least 4.0 mm) | 4.7 mm, 4.2 mm with the softest material | 4.2 mm, **3.95 mm with 10 % less stiffness: below the minimum** |
| 1500 N on any point: stress at the worst fillet | 44 MPa of 54 | 41 MPa of 43 |
| along a kerb edge on the shoulder | forbidden, see below | forbidden: 44.5 MPa, more than its strength of 43 |
| file | `mk3/out/wheel_shell_mjf.stl`, `.step` | `mk3/out/wheel_shell_filament.stl`, `.step` |
| price of 20 segments (estimate) | US$ 3,800 | US$ 160 |

The two exports use different material assumptions. Keep their results separate.

## Shell from a print service

- Order: 20 x `wheel_shell_mjf.stl`, **HP 3D High Reusability PA 11, multi jet fusion**, bead-blasted, dyed black. Not PA12: it breaks at 9 % strain across
  the layers, and a drop from 0.22 m needs up to 14 % at one fillet.
- Size 152 x 201 x 190 mm; the machine (HP Jet Fusion 5200) takes 380 x 284 x 380 mm. Thinnest wall 1.0 mm. The glue joints have 0.3 mm of play for the
  service's tolerance (0.2 mm + 0.2 % on Protolabs' data sheet). Ask for one orientation for all pieces, so that they shrink alike.
- Write this on the order: "Powder: the thick root has a channel with ribs every 3 degrees, each with a window of 5 x 6 mm, all in line. It is open at both
  seam faces. Please blow it out from both sides." Check: a 4 mm pipe brush must go through from seam to seam. Up to 3 g of powder per piece (2 %) are allowed for in the mass.
- Order three `wheel_coupon.stl` in the same batch, standing upright, for the bending test in README.md.
- **Weigh all ten.** A piece has 149 g without powder. Put the heaviest opposite the lightest pair and so on; ten per cent of difference are allowed for.
- Screw inserts M4 go in with a soldering iron at 230 C: two in the free edge, two in the flange, one under every second cap screw.

## The other printed parts

| part | how it stands | filament per part | time per part |
|---|---|---|---|
| web | flat on its side | 11 g PA12 | 0.7 h |
| white ring | on its end face | 13 g PA12 | 0.8 h |
| crown pad | on its outer edge, cells upright | 62 g TPU 85A | 5 h |
| side pad | flat on its back | 58 g TPU 85A | 4.5 h |
| stop strip | face down on a smooth sheet, studs up, solid | 3 g TPU 85A | 0.3 h |

Times are estimates from volume and flow, not from a slicer.

**Side pad: print the closed rib beside the crown solid** (the 12 mm wide band without grooves along the long straight edge; a modifier block with 100 % filling in the slicer), the rest with 0.9 mm walls,
1 mm top and 10 % filling. An upright wheel stands on this rib; hollow it gives way under the robot's own weight on a stair. Do not print the whole pad solid either: the wheel then falls harder, and the
height it survives drops by about 0.01 m.

**First print one crown pad, one side pad and `mk3/out/wheel_pad_saddle.stl`, and test them** (README.md, "The tyre", table with pass marks). Print the other pads only when both pass.
Recommended: press every side pad once on the edge, 3.0 mm for 10 s, and write the force on its back. 560 to 890 N is good, 495 N just enough; print a softer one again.
Then the rebound: drop a steel ball of 20 to 30 mm from 1.0 m onto the block of a pad that lies on a stone floor, five times, on three pads. It may come back to 0.80 m at most (film it in front of a
rule). The landing loads count on a tread that gives back no more than 80 % of a blow's energy (`calc_landing.py`). A pad that springs higher: another filament of the same hardness.

## Putting it together

Tools: one soft ratchet strap 25 mm x 3 m, gloves, a scraper, scales to 1 g.

**Shell ring** (one person, on a flat table, free edge down on baking paper):

1. Lay out the ten in the order found by weighing and try everything without glue. Each segment has its tongues on the same side; put five together
   one after the other, each slid straight onto the tongues of the one before. That is one half. Make the second half the same way.
2. Push the two halves together: both seams close at once, in one straight move. Nothing has to be bent or tilted.
3. Take it apart again, roughen and wipe the laps (isopropanol). Glue one seam after the other with 3M DP8910NS: it stays workable for 10 minutes and holds
   a piece after 16 (3M flyer), so allow 20 minutes per seam, 8 seams for the two halves.
4. Glue the last two seams within the 10 minutes, push the halves together, lay the ratchet strap round the shoulder and tighten it by hand until no
   seam is open.
   Put the flat disc into its seat as a gauge while the glue sets: it must drop in without force. Leave the strap on overnight.

**Crown pads**, before the edge ring is screwed on, no glue and no tools:

1. Hold the pad 3 mm nearer to the free edge than its place and press it down into both grooves.
2. Slide it 2.6 mm away from the edge. Both ribs are now under their lips.
3. When all ten are in, screw on the edge ring. It keeps them from sliding back. A worn pad comes off in the reverse order.

**Stop strips**, on the edge ring before it is screwed on: 3M 9472LE tape on the back of the strip, holes free, then press the three studs through the ring until they snap out on
the other side. The heads of the ring's screws sit in the strip's holes, below its face. A missing or loose strip: do not drive, its place is only 3 mm from the side plate.

**Side pads:** lay the pad on and press on each of the 11 studs until it snaps. To take it off, lift one corner and pull straight away from the shell.

## Limits of use (PA11 shell)

`python3 mk3/cad/calc_wheel.py` prints these values. All loads per wheel; 415 N is the daily peak with 4 kg of cargo.

- **Do not drive along a kerb edge on the wheel's shoulder.** On an edge of 10 mm radius the inner fillet sees 47.5 MPa in every turn; the material breaks at 54.
  Best estimate: 43,000 turns or 80 km (nine smooth test bars of MJF PA11). With a factor of 1.57 on stress for the few bars, surface and moisture: **one
  turn, 2 m**. The truth lies between, so the rule stays.
- Crossing such an edge is fine: 27.8 MPa, at least 1,400 times on the same spot.
- Stairs and kerbs, wheel upright on an edge: at most 820 N per wheel once, 600 N for 20,000 steps, and only with the side pads' rib printed solid. Table, origin and test: README.md, "The tyre".
- Driving upright (crown and the ribs of the side pads): factor 3.1 on stress after 20,000 km.
- Driving on the shoulder, counted for 5 % of the way (an assumption): factor 1.28 after 20,000 km, 1.15 is asked (four times the life).
- Wheel upright on flat ground: at most 2180 N per wheel once, 1440 N for 20,000 times.
- Drop on any point without yield in the load path: 0.22 m at 35.7 kg, 0.20 m with 4 kg of cargo, arms stowed. The inner bearings' static rating sets it, then the
  straps of the disc. The shell itself yields a little at some fillets (up to 14 % strain, it breaks at 25 %).
- **A fall on both wheels at once is allowed from that height only with the body upright within 30 deg, belly down.** Tumbled further, or switched off: no damage up to 0.06 m. From higher the printed rims
  of the side plates hit the ground and may lose segments: look at them before driving on (Service, below). **Whoever carries the robot sets it down belly first.**

**Criteria that were changed on the way, so that nobody has to find out alone:**

- Shell at 1500 N on any point: a factor of 1.5 on strength was asked. It has **1.22** (44 MPa at one fillet, against 54). Against 1.27 times the strength,
  which the FKM guideline allows for a stress peak at a notch of a ductile material (5 % strain), it has 1.55; that is the row the calculation checks.
- Fatigue on the shoulder was judged by a line for sharply notched PA12, and had 1.18 with the filament shell (16.9 MPa). The PA11 shell has 20.4 MPa there and is
  judged by PA11's own tests with the factor of 1.57. By the old line it would have 1.04 after 5,000 km and **0.96 after 20,000 km**. A larger fillet would lower
  the stress, but it makes the shell stiffer and the inner bearings would then allow a smaller drop. Bending test for it: README.md.
- Kerb edge: a factor of 1.5 was asked, then "no first yield". Both were wrong, because this load repeats in every turn. Hence the rule above.

## Filament version of the shell

**Limits of its own.** A drop from more than about 0.13 m can crack the bond between the layers; after any fall look for white lines at the inner fillets. The value
stands on 27 MPa across the layers, which is an assumption until the test below has passed. The segment weighs about 146 g.

A segment stands on the seam face without tongues, brim 8 mm, 8.5 h.

### Printer

- Bed at least 220 x 220 mm, height 180 mm: a segment covers 194 x 191 mm when turned by 8 deg, and is 177 mm high.
- Closed housing, warm (about 60 C inside), no draught: PA12 shrinks and the bond between the layers suffers when they cool too fast.
- Nozzle 0.4 mm; brass will do, the filament has no fibres. 245 ... 260 C, bed 110 C (Gehr FIL-A-GEHR PA12; use your maker's values).
- Dry the filament for 4 ... 6 h at 80 C and print it from a dry box. Wet filament hisses and gives weak layers.
- Layers 0.2 mm, 4 lines round the solid root, 25 % gyroid in it; the thin walls (1.0 ... 1.4 mm) come out as 2 ... 3 lines. No part cooling.
- Why standing: the large stresses of a segment run along the meridian, so they stay inside the layers.

### Layer bond: test every batch

The calculation allows 27 MPa of tension across the layers. That is an assumption: 42 MPa from Stratasys' data sheet (FDM Nylon 12, heated chamber)
times 0.65 for a small printer. The test below proves it for your printer and your roll of filament.

1. `python3 mk3/cad/wheel.py` writes `mk3/out/wheel_coupon.stl`: a strip 60 mm high and 1.2 mm thick with a waist 5 mm wide and an 8 mm hole at each
   end. Stand **five** of them beside the **first** segment (brim 5 mm) and print all together, same settings, same roll.
2. Let them lie in the room for a day. Measure thickness and width of each waist with a caliper.
3. Hang the strip up by an 8 mm bolt with washers through the upper hole, a second bolt through the lower one. Hang on **2.8 kg per mm2 of waist**:
   16.8 kg for 5.0 x 1.2 mm. A canister of water on a bathroom scale is exact enough. Lower it gently, leave it for one minute, feet out of the way.
4. All five hold: the batch is good. One breaks: do not use the segment for the wheel. Dry the filament again, print 5 ... 10 C hotter, repeat.

Do it again for each new roll and after each change of settings.

## Rim of the side plates

Five segments a side, PA12, MJF or SLS (a service prints them), flat on their inner face; the thin nuts are pressed into their pockets with a drop of glue. The rim holds nothing: in a hard tilted landing the
wheel's edge comes in by up to 8 mm and the rim's web, 1.5 mm thick, bends out of its way. Do not make it thicker: a stiff rim hands the frame up to 0.9 kN instead of some 60 N (`calc_ring.py`).

**Bench test, once for each printer or service, before the first build.** The calculation allows 2.5 % of strain, half of what HP bends its test bars to without a break. How often the web stands that is only a line
extended below the lives that were tested (De Biasi and others, 2026: 41 MPa at 100 loads), so it is **not proven** until this has been done:

1. Screw one spare segment with all its screws onto a flat plate of metal whose edge follows a radius of 246 mm (a saw and a file are exact enough), web free, its outer face towards you.
2. Lay a bar with rubber under it along the web, 21 mm outside the edge of the metal (r 267), and press the web away from you by **7 mm**, against a stop: about 7 kg on the whole length. That is some 1.7 % in the web's root.
3. 200 times, about once a second. Then 10 times with a segment that was in the freezer over night, taken out at once.
4. Passed: no white line and no crack at the web's root, at the nuts, at the lip; after 10 minutes the lip stands within 1 mm of where it was. Not passed: do not use the batch, ask for fresh powder or another service.

## Load-path prototypes only

The numerical examples above predate the change of flange, fastener circle and root. Keep the tests but measure the forces and strains again. In particular, keep the 18 through-arch holes on **233.5 mm radius**. The square tube stays centred at 236.5. Using its centre for the holes opens the nut pockets into the flexible web. Inspect the printed ligaments and pocket floors, and check radial runout with the ring assembled. Test the arch wall, nut retention and polymer creep under sustained preload before relying on these joints.

On each side keep the nine lower nut seats at r 234 mm. Six near the detent tracks have a 4.3 mm flat radius, an R1.3 blend, a 1.0 mm floor and M3 × 6 screws. The other three at 200°, 208.5° and 216.5° share a 3.3 mm backing with a 3.0 mm floor and use M3 × 8. Both screw lengths engage 1.5 mm nominally. Keep the plunger paths between the first six seats clear. Inspect sectioned samples before applying preload.

Under the lip the light line occupies radii 283 to 285 mm. Its outer face and the inside face of the preformed carbon arc share a nominal radius of 285 mm. Allow 0.1 mm axially for mounting tape on the arc. Verify actual laminate, silicone and tape thicknesses together, including runout. Leave the PA12 intact at the ends of the arc. A recessed strip failed the refined landing calculation. See the [redesign study](../handoff/redesign.md).

### Machined deck

Do not use the former sheet-metal drawing for this candidate. Mill the channel from stress-relieved 7075-T651 plate. Require certified minima of 430 MPa yield and 490 MPa tensile for the relevant stock thickness and directions. Check through-thickness properties and corrosion protection. Rough both faces in stages and measure flatness and rail spacing unclamped before finishing. The 300 × 120 mm channel has a 4 mm web, 7 mm rails, inside R4, outside R7. Keep the IMU datum and four windows.

Tap 14 M4 × 0.7 holes through the rails. Preserve the countersinks in the side plates. Use M4 × 12 flat-head screws with class 10.9 shank strength (ISO 10642 reduced head loadability, verify 010.9 marking and head proof). Keep the 2.9 N m torque target, subject to a preload test with the actual finish and threadlocker. No clinch nuts here. Mask threads during anodising. Measure the installed length, effective engagement, torque–tension scatter, thread stripping load and clearance to the moving drawer. Check that removing the short ears does not expose a path for loose payload. The nominal assembly and linear calculations cannot qualify these details.

## Service

After a landing within the limit (0.22 m, 0.20 m with cargo): look at the shell where it landed, at the inner fillets beside the disc's flange. White lines or a crack: change the segment.

After a fall from higher up, or tumbled or switched off from more than 0.06 m, or if nobody knows the height, before the robot drives again:

1. Drives without power: turn each wheel by hand once round, slowly. It must run evenly. If it catches or grinds, change the inner bearings; they are the first to give.
2. Take the cap and the foam plug off and look along the ten pairs of straps. A strap that is bent, or a crack at its root: change disc or star.
3. Measure the seam between wheel and printed rim in eight places, without leaning on the rim (10 N already bend it by 3 mm), then turn the wheel by half and measure again: 3 mm between rubber strip and rim.
   More than 0.5 mm of difference: hub, snout or side plate is bent, or a segment of the rim (then only over its own length).
4. All ten rubber strips sit tight, each with its three studs, and are not cut.
5. Shell: no crack along the seams and at the inner fillets. Pads: every stud in its place.
6. While the cap is off: the screws of hub and snout still hold their torque.
7. If the arms were out: move both once through their whole range by hand.
8. If the robot had tumbled: look along the printed rims of both side plates, between the wheels, also at the root of the thin web. White line, crack, or a lip that stands out or in by more than 1 mm: change that
   segment (below).
9. If a tip of an arm took a side blow (the robot fell over onto an arm that was out): the bearing in the side plate at that arm's pivot (61902) and the one inside the arm's motor may have small dents.
   Motor without power, take the tip and swing the arm slowly from stop to stop, twice. A click or a rough spot always at the same angle: change the 61902; if it stays, the motor. Then push the tip
   sideways by hand, both ways: more play than at the other arm means the same.

**A segment of the shell:** saw it out along its seams, clean the laps, bond a new one in.

**A segment of the printed rim:** wheel off, plug of the light line apart in the bowl, peel the light line and carbon arc together from under the lip. Then the segment's own screws. The belt panel stays on. New mounting
tape under the strip afterwards.
