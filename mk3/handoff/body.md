# Body module (`mk3/cad/body.py`), with the frame's proof in a hard landing

## Now
Changed 23 December, 01:15 UTC. Not frozen.
- **Works (shape h8, before the changes below):** `checks.py --full` 0 problems (1,076 parts), `calc_drop.py` with rigid inertia: every row of the frame above its mark, rear arm on its plate too (lowest: edge of the wheel on the rim 1.18 of 1.15,
  deck under LC7 1.51 of 1.5). In time (coarse mesh, 0.22 m, empty) the frame holds as well: pan 1.30, plate_R 1.68, deck 1.66 of 1.15.
- **Found by the landing in time:** batteries, drawers, bays, mast and small modules feel 40 to 60 g and more, not the 31 g they were judged at. Table and how it was made: "Landing: what a module feels" below.
- **Decided:** every module at its own frequency +- 15 %, battery 1.5, all others 1.15 against yield; drawers 1.5 kg each instead of 2, rear bay up to 2, 4 kg in all; cells bonded into both holders (a pack is
  replaced as a whole); weight stays below 35.7 kg (drawing: 35.69).
- **Drawn after h8, not built as a whole yet:** two posts per battery pack, 17 teeth and rubber stops at the mast, drawers held by two bolts in both side plates, bends of pan and deck with real radii, ends of the pan at x 157.5 (an arm run into its
  stop touched them in `sweep.py`), radius at the foot of the battery's housing.
- **In work:** `calc_modules.py` (battery and drawer by finite elements at the new loads, then one table over every part above 50 g with its fastening), `calc_landing.py` (writes `landing.npz`; the present file is from the coarse mesh of h8).
- **Next:** build of everything as h9; `checks.py --full`, `sweep.py`, `service.py`, `sequence.py`, `packing.py`, `calc_drop.py` (level fall `LEVEL` is new in it), `calc_landing.py`, `calc_modules.py`, `calc_plate.py`, `calc_arm.py`, `calc_drop.py --finer`.
- **Blocked by:** nothing.
- **To go on:** `python3 mk3/cad/calc_modules.py` (4 GB, needs pypardiso and `landing.npz`).

## What the next owner must know
**Limits agreed:** robot 35.7 kg as built (`iface.M_ROBOT`), cargo at most 4 kg (2 per drawer, 2 in the rear bay). Landing 0.22 m empty, 0.20 m with 4 kg: factor 1.15 against yield at every pitch. Everything else
1.5, only LC7b 1.2. Seam between wheel and plate 3 mm, the wheel itself uses 0.6 of it: no contact at 50 N. Nothing may touch in any load case. Centre of mass at least 15 mm below the axle with 2 kg in the
rear bay (15.9 now).

**Runs on the final build, each must end well:** `checks.py --full`, `calc_body.py`, `calc_plate.py` (5 GB, half an hour), `calc_drop.py`, `calc_arm.py`, `calc_room.py` (wheel), `fea.py body`,
`fea.py arm`, `sweep.py`, `sequence.py`, `service.py`, `packing.py`, `bom.py`. `cad/freeze.py` runs all of them on one commit; to work on a copy with one build for many runs:
```bash
python3 mk3/cad/freeze.py --tree --work DIR --prepare        # copy of the files as they are
cd DIR/tree && python3 mk3/cad/freeze.py --work DIR --only build        # DIR/build.pkl, about 4 minutes
python3 mk3/cad/freeze.py --run DIR calc_drop.py        # any tool of mk3/cad on that build
```
- `calc_drop.py` needs `pypardiso` (pip). A coarse mesh (`Frame(h=14)`) takes a third of the memory and is good for comparing, not for the proof.
- `calc_plate.py` writes `tilt.json`, and `calc_arm.py` loads the RS04's output bearing with it: run it first, then `calc_arm.py`. It exits with an error once when the stored numbers were old.
- `calc_plate.py` holds the plate rigidly at its screws, so its rows "plate alone" come out too high beside the deck's last screw and are printed for information; `calc_drop.py` judges the same cases on the whole frame.

**Why things are as they are**
- Only pan, deck and the axle join the two plates, and nothing heavy between them hangs on one plate: in a hard landing the axle turns by up to 11 mrad and the plates shift by 0.6 mm.
- The ring between the two drives makes them one stiff axle. Without it the hubs lean 15 to 25 mrad in a landing. It is measured and shimmed on the bench, before the frame closes round it.
- The arch (square tube on the outer face of each plate) holds the top of the rim, because the arms sweep everything between the plates there.
- Pan 1.5 mm, not 2: the press nuts would touch the drawers.
- The mast's rods are 7075-T6: they come back after a blow of 490 N on the LiDAR's head. A sideways fall on the head faster than about 0.8 m/s bends them (by hand; 15 kg behind the head is an estimate).
  They are a spare part, two are in the parts list. The mast stays up on stairs, because localisation needs the LiDAR.
- Assumed, to be asked of the makers (list in `cad/README.md`): alloy, thread depth and allowed load of the rear face of the RobStride RS04, grade of its front cover's screws.

**Not verified on a data sheet:** Neutrik DBA cap and 16 mm button, Adafruit 3006 and 5648, Littelfuse holder, FHAC0002, angled M12 lidar cable, Molex 146153, Nichicon LGW, USB-C plugs, Waveshare
adapter, LED strip, angled SMA plugs, LTE antenna, Sunon fan, the mast's pad spring, the 8 mm pins (DIN 7979). The computer's carrier (J401) states 60 C, which is passed standing still above about 30 C outside.
Nothing has been built or measured on real parts.

## Landing: what a module feels
g along the radius / g sideways on a light part, by the part's own frequency (Hz) on the piece that carries it. The two numbers are the largest of each and need not fall together.

| place | rigid | 200 | 140 | 100 | 80 | 65 | 50 |
|---|---|---|---|---|---|---|---|
| plate L, at the pack | 35 / 25 | 44 / 40 | 41 / 27 | 49 / 24 | 54 / 27 | 57 / 40 | 59 / 54 |
| plate R, at the pack | 35 / 24 | 46 / 37 | 41 / 29 | 48 / 29 | 52 / 32 | 55 / 40 | 57 / 43 |
| plate L, computer | 38 / 28 | 43 / 34 | 41 / 33 | 50 / 37 | 54 / 39 | 58 / 61 | 60 / 52 |
| plate R, converters | 39 / 29 | 49 / 32 | 42 / 33 | 51 / 35 | 54 / 37 | 57 / 38 | 61 / 58 |
| pan, front | 36 / 36 | 58 / 64 | 45 / 82 | 48 / 45 | 52 / 39 | 55 / 36 | 58 / 38 |
| pan, rear | 41 / 37 | 55 / 70 | 43 / 85 | 48 / 46 | 52 / 40 | 54 / 36 | 57 / 37 |
| bay, front | 37 / 37 | 53 / 36 | 43 / 44 | 50 / 30 | 54 / 32 | 57 / 35 | 60 / 37 |
| bay, rear | 50 / 29 | 85 / 58 | 53 / 39 | 50 / 29 | 57 / 31 | 59 / 36 | 62 / 38 |
| mast's head | 57 / 52 | 98 / 79 | 59 / 168 | 56 / 57 | 64 / 49 | 66 / 51 | 69 / 56 |
| mast box | 39 / 29 | 59 / 37 | 45 / 42 | 49 / 28 | 55 / 30 | 57 / 35 | 60 / 38 |
| drives | 35 / 30 | 44 / 35 | 39 / 40 | 47 / 24 | 51 / 27 | 54 / 31 | 57 / 33 |

Made by `cad/calc_landing.py` from the frame of `calc_drop.py` in shape h8: elements of 14 mm (312,856 nodes), all its modes up to 350 Hz with 2 % damping, 3 % for the part itself; empty robot from 0.22 m on one wheel at |y| 142 and 190, on both wheels at
|y| 90, at 109 and with the axle 2 deg off, each at 12 pitches. Valid for parts below about 0.5 kg; batteries, drawers and the bay's cargo act back on the frame and are springs of their own in the model. The fine mesh will replace this table;
the program prints it at the end of every run, the program's own table is the one that counts.
