# Body module (`mk3/cad/body.py`), with the frame's proof in a hard landing

## Now
Changed 23 December, 00:20 UTC. Not frozen.
- **Layout:** the mast box stands on four lugs of the ring between the drives (8 screws M4, 4 pins 8 mm), moves with the axle, touches neither plate and carries mast and both bays. There are no bulkheads any more.
- **Corrected after a fine run of `calc_drop.py`** (it found 1.11 to 1.47 where 1.15 to 1.5 is asked): walls of the mast box doubled on the lugs, deck 3 mm, pan flange to x 150, window of the plate further from the arm's ring.
- **Works on this shape:** `checks.py --full` with 0 problems (1,076 parts), 35.615 kg, centre of mass 20.7 mm below the axle. On the shape before: `sequence.py` (drives, ring, mast box, mast and bays are one unit from the bench).
- **Running:** `calc_drop.py` (both arms on their plates and the landing of an arm's tip, LC8, are new in it), `fea.py body`, `sweep.py`, `service.py`; then `calc_plate.py` (writes `tilt.json`), `calc_arm.py`, `calc_drop.py --finer`.
- **Does not hold, found by scaling the 5 g rows to a landing (31 g along the radius, 18 g sideways):** lugs of the battery pack 0.86, tooth of the mast's rack 0.84, latch and flange of a drawer with 2 kg 0.42.
  **So 0.20 m with 4 kg is proven for wheel and frame only.** Decided: packs first (1.5 against yield, also for the hold of cells and bus bars), a rubber stop and a stronger rack for the mast,
  a positive steel lock on both sides of each drawer (1.15, 2 kg and drawer), then a table by program over every part above 50 g (LC-M in `iface.py`).
- **Level fall:** the tread's crown stays. The rims of the plates touch the floor only with the body pitched by more than about 36 deg; the control turns the belly down in a fall, tumbled or switched off the
  limit is 0.05 m (`cad/README.md`). `calc_drop.py` has the case (both hubs at once, `LEVEL`); not run yet.
- **`sweep.py` found 4 places** where an arm run into its stop (-93.3 deg) touches the end of the belly pan; pan and strips now end at x 157.5 (`X_END`). Drawn, not swept yet.
- **Drawn after h8, not built as a whole yet:** the above, bends of pan and deck with real radii, two posts per battery pack, 17 teeth and rubber stops at the mast, `calc_modules.py` (battery: frame 1.23 of 1.5).
- **To go on:** `python3 mk3/cad/calc_drop.py` (about 22 GB, 40 minutes on 4 cores; the last line must be `FRAME HOLDS`).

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
