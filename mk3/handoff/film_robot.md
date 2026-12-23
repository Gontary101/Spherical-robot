# Film, section "the robot": how it is built and how its parts work together

## Now
23 December 2026, 05:35 UTC. Started today. No picture yet.
- **Works:** nothing to show yet. `tools/robot_parts.py` (every single part and screw with its name, box, mass; every cable with its middle line) is written, first run under way.
- **Running:** the CAD of today with these names, on the rented processors.
- **Next:** the parts laid out on the floor (`tools/robot_layout.py`), then one still for each kind of picture, a sheet to the coordinator, only then motion.
- **Blocked by:** nothing for drafts. Final frames: the frozen CAD (`freeze.md`) and the coordinator's word.
- **To go on:** read "Shots" and "How" below.

## Shots
First in the film, before `home`; `inside` goes. 24 frames a second, about 25 s. Everything in the workshop (`workshop.blend`), its light and its white, plus work lamps that could stand there (`"lamps"` in film.json).

| id | s | picture | how things move | caption |
|---|---|---|---|---|
| `parts` | 4.0 | every part and screw laid out on the floor, seen from above; begins close over rows of screws, rises until all of it is in the picture | camera only | number of parts, counted from the CAD |
| `assembly` | 7.0 | goes on where `parts` ends: the units are put together over their places, then they meet in the middle: frame, drives, wiring, packs, arms, hubs, shells, tread, caps; ends as the closed ball | order and directions of `mk3/out/sequence.json` (cad/sequence.py) | none, or "In the order of the building guide" |
| `drive` | 2.5 | close: drive, ring between the drives, hub, spokes, the wheel turns | joint of the wheel, at a real speed | name of the parts |
| `arm` | 2.5 | close: the arm swings out; actuator, trunnion, detent pins and balls, tip wheels | joint of the arm, angles of `mk3/out/unfold.json`, speed of the recording | |
| `mast` | 2.5 | close: the mast goes up on its rack; or a battery pack with its cells slides in; or a drawer with its two bolts: the two best looking of `drive`, `arm` and these three | lift of the mast, the pinion turns with it | |
| `clear` | 4.0 | closed robot on the floor, tread and covers turn clear, arms unfold and wheels turn, shell comes back | physics recording (`takes.py`) | "Shell shown transparent" |
| `section` | 2.5 | a plane goes through the robot, true cut of the CAD | nothing moves but the plane | "Section through the axle" |

## Rules
- Counted, not claimed: numbers in captions come from `parts.json`.
- 0 pairs of parts through each other in every shot (steps of 1.5 mm), nothing through floor or furniture; what lies on the floor touches it (0.5 mm) and is stable (centre of mass over the contact).
- Nothing is placed by hand: a rule places it, so that all of it can be made again after a change of the CAD.
