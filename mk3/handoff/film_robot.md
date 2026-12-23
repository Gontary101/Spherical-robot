# Film, section "the robot": how it is built and how its parts work together

## Now
23 December 2026, 06:35 UTC. Stills of all five kinds exist with the CAD of this morning (not in the repository: scratchpad/robotfilm/pic), nothing approved yet.
- **Works:** `robot_shots.py` renders laid out, assembly, mechanism on the bench, robot as it stands at a step of the assembly, shell turned clear, cut at a plane. `tools/robot_layout.py`: 949 pieces (1,126 parts,
  4.4 x 2.5 m), 0 faults, 4 mm apart at least. `tools/robot_build.py free`: plan of the whole assembly, 7.4 s, **not yet free of collisions**.
- **Running:** the same plan with the search for free ways (`robot_build.py` without `free`), then the proof (`robot_build.py check`).
- **Next:** a sheet with one still of each kind to the coordinator, then motion.
- **Blocked by:** nothing for drafts. The drawers' locks are stuck in the sequence.json of 06:17 (being repaired by the body's owner). The recording `unfold` has the two arms in each other at 2.58 to 2.62 s: `clear`
  waits for the corrected one (film agent). Final frames: the frozen CAD (`freeze.md`) and the coordinator's word.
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

## How
All in `mk3/demo/film`. `ROBOT` is a folder with everything about one state of the CAD: robot.glb, robot.json, parts.json (robot_parts.py), sequence.json (cad/sequence.py of the same CAD), robot_layout.json, robot_build.json.
1. `<Python of the CAD> tools/robot_parts.py <ROBOT>`: about 10 minutes, 2 GB.
2. `ROBOT=.. python3 tools/robot_layout.py draw`: 1 minute; ends with an error if a part is missing, tips over or touches another. `items.pkl` in the folder is its cache: delete it when robot.glb is new.
3. `ROBOT=.. python3 tools/robot_build.py`: plan of the assembly, held against every other part.
4. `ROBOT=.. FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> --scale .667 --samples 64`; then `finish.py view`.
What a shot can ask for stands at the head of `robot_shots.py`. Work lamps: `"lamps"` in the shot. The middle of the robot is black on black: it gets its shape from large soft boxes that it reflects (one near the camera, one where a mirror in the robot's plane would show it).
