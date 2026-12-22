# Body module (`mk3/cad/body.py`), with the frame's proof in a hard landing

## Now
Changed 22 December, 23:02 UTC. Not frozen. The layout is settled, the last proofs run on it.
- **Layout:** the mast box stands on four lugs of the ring between the drives (8 screws M4, 4 pins 8 mm), moves with the axle, touches neither plate and carries mast and both bays. There are no bulkheads any more.
- **Works on a coarse mesh (`calc_drop.py`, 1.15 needed in a landing):** box 1.58, ring 2.3, pan 1.35, deck 1.74, plates 1.25, M2.5 in the drive's cover 1.26. 490 N on the raised head: box 1.73, pins 1.72 (1.2 needed), so the
  mast's rods go first. An arm on its plate: LC7 1.56, LC7b 1.33, deck under it 1.88 and 1.57. 50 N on the rim leaves 0.54 mm; it touches at 64 N. First mode 50 Hz (plates), mast up 72 Hz.
- **Works on the build before the last small changes:** all 66 rows of `calc_body.py`, wiring, packing, parts list; 35.52 kg, centre of mass 20.7 mm below the axle (15.9 with 2 kg in the rear bay).
- **Changed since then:** deck 2.5 mm with flanges to x 138, pan and deck end at x 161.5 (the arm's tube passed at 0.6 mm), no pocket in the plate beside the arm's actuator, corners in the ring's windows, build order:
  drives, ring, mast box, mast and bays are one unit from the bench.
- **Running:** full build with `checks.py --full`, `sequence.py`, `service.py`, `sweep.py`, `fea.py body`; `calc_drop.py` on the fine mesh.
- **Then:** `calc_plate.py` (writes `tilt.json`), bearing row of `calc_arm.py`, `calc_room.py` (owner of the wheel), numbers into `cad/README.md`, "body frozen".
- **Blocked by:** nothing. **To go on:** `python3 mk3/cad/calc_drop.py` (about 21 GB, 11 minutes on 4 cores; the last line must be `FRAME HOLDS`).

## What the next owner must know
**Limits agreed:** robot 35.6 kg as built (`iface.M_ROBOT`), cargo at most 4 kg (2 per drawer, 2 in the rear bay). Landing 0.22 m empty, 0.20 m with 4 kg: factor 1.15 against yield at every pitch. Everything else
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
