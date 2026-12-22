# Body module (`mk3/cad/body.py`), with the frame's proof in a hard landing

## Now
Changed 22 December, 21:26 UTC. Not frozen. `body.py` is one step ahead of every proof.
- **Works** (last build with the bulkheads, 18:44 UTC): 1,054 parts, 35.14 kg, `checks.py --full` 0 problems, arm and mast sweeps clear, 50 N on the rim leaves 0.43 mm free.
- **Failed in a landing, coarse mesh (1.15 needed):** bulkheads on both plates 0.4; with leaf springs 0.20; on the right plate alone 0.23, with a shelf 0.40: mast and bays then swing by 11 mm.
- **New layout, in `body.py`:** no bulkheads. The mast box stands on four lugs of the ring between the drives (8 screws M4, 4 pins 8 mm), moves with the axle, touches neither plate and carries both bays.
  Ring and box alone, quick calculation: landing 1.5 (box) and 1.9 (ring); 490 N on the raised head 1.2 and 1.8, so the mast's rods go first. NOT yet proven in the whole frame.
- **Also changed with it:** pan and deck end at x 162 with a bonded strip under each end; slot of the drawer latch narrower; bays 2 mm thick; guide block held in three walls.
- **Open:** left plate beside the deck's last screw, LC7 1.30 of 1.5 and LC7b 1.12 of 1.2, the sheets taken as rigid there; pan, deck and rim with 700 N at the rim (0.97 ... 1.05 before the longer strips).
- **Running:** the whole frame on a coarse mesh, and a full build with checks, sequence, service, sweep.
- **Then:** fine mesh, every run of the list below on that build, tell the owner of the wheel, numbers into `cad/README.md`, "body frozen".
- **Blocked by:** nothing. **To go on:** `python3 mk3/cad/calc_drop.py` (about 21 GB, 11 minutes on 4 cores; the last line must be `FRAME HOLDS`).

## What the next owner must know
**Limits agreed:** robot at most 35.3 kg as built, cargo at most 4 kg (2 per drawer, 2 in the rear bay). Landing 0.22 m empty, 0.20 m with 4 kg: factor 1.15 against yield at every pitch. Everything else
1.5, only LC7b 1.2. Seam between wheel and plate 3 mm, the wheel itself uses 0.6 of it: no contact at 50 N. Nothing may touch in any load case. Centre of mass at least 15 mm below the axle with 2 kg in the
rear bay (16.0 now).

**Runs on the final build, each must end well:** `checks.py --full`, `calc_body.py`, `calc_plate.py` (5 GB, half an hour), `calc_drop.py`, `calc_arm.py`, `calc_room.py` (wheel), `fea.py body`,
`fea.py arm`, `sweep.py`, `sequence.py`, `service.py`, `packing.py`, `bom.py`. `cad/freeze.py` runs all of them on one commit; to work on a copy with one build for many runs:
```bash
python3 mk3/cad/freeze.py --tree --work DIR --prepare        # copy of the files as they are
cd DIR/tree && python3 mk3/cad/freeze.py --work DIR --only build        # DIR/build.pkl, about 4 minutes
python3 mk3/cad/freeze.py --run DIR calc_drop.py        # any tool of mk3/cad on that build
```
- `calc_drop.py` needs `pypardiso` (pip). A coarse mesh (`Frame(h=14)`) takes a third of the memory and is good for comparing, not for the proof.
- `calc_plate.py` writes `tilt.json`, and `calc_arm.py` loads the RS04's output bearing with it: run it first, then `calc_arm.py`. It exits with an error once when the stored numbers were old.
- Changed after their last run, so to be repeated: `service.py` and `sequence.py` (way out of the ring's screws, slot of the drawer latch), `calc_arm.py` (bond of the hub 11.85 mm: 1.49 of 1.5 before).

**Why things are as they are**
- Only pan, deck and the axle join the two plates, and nothing heavy between them hangs on one plate: in a hard landing the axle turns by up to 11 mrad and the plates shift by 0.6 mm.
- The ring between the two drives makes them one stiff axle. Without it the hubs lean 15 to 25 mrad in a landing. It is measured and shimmed on the bench, before the frame closes round it.
- The arch (square tube on the outer face of each plate) holds the top of the rim, because the arms sweep everything between the plates there.
- Pan 1.5 mm, not 2: the press nuts would touch the drawers.
- The mast's rods are 7075-T6: they come back after a blow of 490 N on the LiDAR's head. A sideways fall on the head faster than about 0.8 m/s bends them (by hand; 15 kg behind the head is an estimate).
  They are a spare part, two are in the parts list. The mast stays up on stairs, because localisation needs the LiDAR.
- Assumed, to be asked of the makers (list in `cad/README.md`): alloy, thread depth and allowed load of the rear face of the RobStride RS04, grade of its front cover's screws.

**Not verified on a data sheet:** Neutrik DBA cap and 16 mm button, Adafruit 3006 and 5648, Littelfuse holder, FHAC0002, angled M12 lidar cable, Molex 146153, Nichicon LGW, USB-C plugs, Waveshare
adapter, LED strip, angled SMA plugs, LTE antenna, Sunon fan, the mast's pad spring. The computer's carrier (J401) states 60 C, which is passed standing still above about 30 C outside.
Nothing has been built or measured on real parts.
