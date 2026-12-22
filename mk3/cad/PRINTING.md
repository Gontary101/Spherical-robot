# Printing the wheels

Printed parts of one wheel: 10 shell segments, 10 webs, 5 white rings (PA12), 10 crown pads and 10 side pads (TPU 85A). The right wheel's pads are
mirrored prints; everything else is the same on both sides. Print times are estimates from volume and flow, not from a slicer.

| part | how it stands | filament per part | time per part |
|---|---|---|---|
| shell segment | on the seam face without tongues, brim 8 mm | 150 g PA12 | 8.5 h |
| web | flat on its side | 9 g PA12 | 0.6 h |
| white ring | on its end face | 13 g PA12 | 0.8 h |
| crown pad | on its outer edge, cells upright | 64 g TPU | 5 h |
| side pad | flat on its back | 50 g TPU | 4 h |

One wheel: about 95 h of PA12 and 90 h of TPU.

## Printer for the shell

- Bed at least 220 x 220 mm, height 180 mm: a segment covers 194 x 191 mm when turned by 8 deg, and is 177 mm high.
- Closed housing, warm (about 60 C inside), no draught: PA12 shrinks and the bond between the layers suffers when they cool too fast.
- Nozzle 0.4 mm; brass will do, the filament has no fibres. 245 ... 260 C, bed 110 C (Gehr FIL-A-GEHR PA12; use your maker's values).
- Dry the filament for 4 ... 6 h at 80 C and print it from a dry box. Wet filament hisses and gives weak layers.
- Layers 0.2 mm, walls 4 lines, 25 % gyroid; walls of 1.2 mm come out as 3 lines. No part cooling.
- Why standing: the large stresses of a segment run along the meridian, so they stay inside the layers.

## Layer bond: test every batch

The calculation allows 27 MPa of tension across the layers. That is an assumption: 42 MPa from Stratasys' data sheet (FDM Nylon 12, heated chamber)
times 0.65 for a small printer. The test below proves it for your printer and your roll of filament.

1. `python3 mk3/cad/wheel.py` writes `mk3/out/wheel_coupon.stl`: a strip 60 mm high and 1.2 mm thick with a waist 5 mm wide and an 8 mm hole at each
   end. Stand **five** of them beside the **first** segment (brim 5 mm) and print all together, same settings, same roll.
2. Let them lie in the room for a day. Measure thickness and width of each waist with a caliper.
3. Hang the strip up by an 8 mm bolt with washers through the upper hole, a second bolt through the lower one. Hang on **2.8 kg per mm2 of waist**:
   16.8 kg for 5.0 x 1.2 mm. A canister of water on a bathroom scale is exact enough. Lower it gently, leave it for one minute, feet out of the way.
4. All five hold: the batch is good. One breaks: do not use the segment for the wheel. Dry the filament again, print 5 ... 10 C hotter, repeat.

Do it again for each new roll and after each change of settings.

## Service

After a fall from about 0.3 m: no yield in the load path, local plastic strain in a shell segment possible, segment replaceable. Look for white
lines or cracks at the inner fillets beside the disc's flange. To replace a segment, saw it out along its seams, clean the laps, bond a new one in.
