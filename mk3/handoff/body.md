# Body module (`mk3/cad/body.py`), with the frame's proof in a hard landing

## Now
Changed 22 December, 20:35 UTC. Not frozen.
- **Works** (whole robot, ring and arches in, build of 22 December 18:44): 1,054 parts, 35.14 kg, centre of mass 20.8 mm below the axle, `checks.py --full` 0 problems, arm and mast sweeps proven
  clear. 50 N on the rim: 1.97 mm, 0.43 mm stay free, it would touch at 61 N (without ring and arches 4.95 mm: it touched).
- **Fails:** bulkheads in a landing from 0.22 m. Tied to both plates: factor 0.4 (1.15 needed). With a flange as a leaf spring (what `body.py` holds now): 0.20, worse, and 0.30 in the plate beside it
  (coarse mesh). Cause: the axle turns by up to 7 mrad against the frame, so the plates move by about 0.6 mm against each other in every direction; whatever joins both beside the axle takes that up.
- **Next, being drawn:** both bulkheads on the RIGHT plate only (the rear one below the folded rear arm), mast and bays hang on that plate alone; no leaf, no pocket behind it.
- **Also open in that run:** deck 0.95 and pan 0.99 where the wheel's edge presses on the rim (coarse mesh, 650 N; 700 N is now asked).
- **Then:** new build and every run of the list below on it, tell the owner of the wheel (his `calc_room.py` needs the final plates), numbers into `cad/README.md`, "body frozen".
- **Blocked by:** nothing. **To go on:** `python3 mk3/cad/calc_drop.py` (about 21 GB and 11 minutes on 4 cores; the last line must be `FRAME HOLDS`).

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
- `calc_plate.py` takes the screws of the bulkheads as stiff supports of the left plate. With both bulkheads on the right plate those supports are gone: it must run without them (LC5, LC7, LC7b again).
- Changed after their last run, so to be repeated: `service.py` and `sequence.py` (way out of the ring's screws, slot of the drawer latch), `calc_arm.py` (bond of the hub 11.85 mm: 1.49 of 1.5 before).

**Why things are as they are**
- The ring between the two drives makes them one stiff axle. Without it the hubs lean 15 to 25 mrad in a landing. It is measured and shimmed on the bench, before the frame closes round it.
- The arch (square tube on the outer face of each plate) holds the top of the rim, because the arms sweep everything between the plates there.
- Pan 1.5 mm, not 2: the press nuts would touch the drawers.
- The mast's rods are 7075-T6: they come back after a blow of 490 N on the LiDAR's head. A sideways fall on the head faster than about 0.8 m/s bends them (by hand; 15 kg behind the head is an estimate).
  They are a spare part, two are in the parts list. The mast stays up on stairs, because localisation needs the LiDAR.
- Assumed, to be asked of the makers (list in `cad/README.md`): alloy, thread depth and allowed load of the rear face of the RobStride RS04, grade of its front cover's screws.

**Not verified on a data sheet:** Neutrik DBA cap and 16 mm button, Adafruit 3006 and 5648, Littelfuse holder, FHAC0002, angled M12 lidar cable, Molex 146153, Nichicon LGW, USB-C plugs, Waveshare
adapter, LED strip, angled SMA plugs, LTE antenna, Sunon fan, the mast's pad spring. The computer's carrier (J401) states 60 C, which is passed standing still above about 30 C outside.
Nothing has been built or measured on real parts.
