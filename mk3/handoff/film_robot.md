# Film, section "the robot": how it is built and how its parts work together

## Now
23 December 2026, 10:20 UTC. **Order and rhythm approved by the owner on v1, 23 Dec** ("Garde ce rythme"): `parts` 3.0 s, `assembly` 9.0, `drive` 2.2, `arm` 2.6, `pack` 2.4, `clear` 3.6, `section` 2.5; 25.3 s in all. In the assembly the moments of v1 stay too (seconds of the shot): everything lies still until 0.10, robot in its units 2.10, hemisphere on at 4.70, last part on at 7.64, touches the floor at 8.54, end 9.0; `tools/robot_cut.py` (WAY) ties every new plan to them. v1: scratchpad `robotfilm/robot_section_v1.mp4`. **Next: v2, same length and pace; final frames only on the frozen CAD.** The CAD changes once more (flanges of pan and deck, last screws; the rim of the side plates becomes a printed ring of its own, plate_rim_L0 to L4 and R0 to R4, look nylon; light line at 40 %; belt panels end 8.5 mm before the ring): nothing is prepared by hand for particular screws, the floor's layout must take ten more parts.
- **Asked for by the coordinator for v2:** units are built first, low over the floor, then they come together, arms close one after the other, fewer parts in the air, tread pressing in, every frame. Light patch and spoked wheel in the assembly at 4 to 6 s about one stop darker, `drive` upper spokes the same. `pack`: low light from the front, the 39 cells can be counted. `arm` and every part shown alone: on a plain black stand that would hold (done: `"stand"` in robot_shots.py). `section`: title "Section", line "Cut through the axle, everything in its place" (done). `clear`: the arm's tip not behind the caption (picture shifted, to be looked at).
- **Card:** the T4 goes at about 10:45 UTC. Until the next one: proofs, verify in finer steps, stills with few samples on processors.
- **Bettered since, asked for by the coordinator:** `clear`: thinner shell, spokes, cells, wiring and boards can be read, ball larger. `drive`: caption beside the spokes. `arm`: nothing blown out any more. `parts`: every part in the picture at the end.
- **Works:** `robot_shots.py` renders all kinds. Layout 0 faults (949 pieces, 1,126 parts). The assembly has a plan in which all 949 pieces find a way (`robot_build.py`: 0 not free, 13.8 s of plan, 9.0 s of film). `robot_shots.py -- verify`: drive, mast, battery pack (every 12th frame), arm (every 6th) 0 violations; `section` 0 in what was looked at before the time was up.
- **Preview v1:** all seven shots at 640x360, 24 samples; the assembly in it is of an older plan (arms' tips through each other near the end, some screws and pads touch on their way), written on its frames.
- **Plan of now (v2):** arms one after the other; screws between the drives go sideways out of their windows; pads leave their dovetail before they turn off; screws turn about their own axis; snap studs and the turning middle of the arms' drives are treated as in `cad/sequence.py` and `cad/sweep.py`.
- **Decided:** one place and height for the robot from the first part to the last, openly a device of the film (no stand); soft touch-down at the end from the physics recording. Camera closer as the robot grows, ball over half
  the picture's height when the hemispheres close. Fewer parts in the air, half the blur on small ones. Arm view closer, detent to be read. Section 2.5 s, whole ball, foam with its beads. `drive`, `arm`, battery pack
  or mast as close views. Every piece has a free way or goes in with its unit; cables may lie bent in place, but go through nothing.
- **Running:** the proof of the plan v2, `robot_build.py check 1.5`, on rented processors. In samples of it only the stand-in of the drawer locks and two cells of a pack touched; `robot_build.py mend` gives such pieces another way.
- **Next:** faults of the proof written on the frames, the preview to the coordinator; verify for `arm`, `clear`, `section` and all shots in finer steps; one line to the film agent (hooks: `robot_shots.Actors`, `robot_shots.ready`).
- **Blocked by:** the drawers' locks have no way in the sequence.json of 06:17 (a stand-in is used in the preview; the body's owner repairs it). The recording `unfold` has the two arms in each other at 2.58 to 2.62 s: `clear` waits for the corrected one. `clear` and `assembly` need its entry in `out/joints.json` before they may be final.
- **To go on:** read "Shots" and "How" below.

## Shots
First in the film, before `home`; `inside` goes. 24 frames a second, about 25 s. Everything in the workshop (`workshop.blend`), its light and its white, plus work lamps that could stand there (`"lamps"` in film.json).

| id | s | picture | how things move | caption |
|---|---|---|---|---|
| `parts` | 3.0 | every part and screw laid out on the floor, seen from above; begins close over rows of screws, rises until all of it is in the picture | camera only | number of parts, counted from the CAD |
| `assembly` | 8 to 9 | goes on where `parts` ends: the units are put together over their places on the floor, then they come to the middle one after the other: frame, drives, wiring, packs, arms, hubs, hemispheres, caps; the closed ball sinks on its wheels | order and directions of `mk3/out/sequence.json` (cad/sequence.py) | none, or "In the order of the building guide" |
| `drive` | 2.2 | close: drive, ring between the drives, hub, spokes, the wheel turns | joint of the wheel, at a real speed | name of the parts |
| `arm` | 2.6 | close: the arm snaps out of its detent and swings out; the plate before it is shown clear; actuator, detent pins and balls, trunnion, tip wheels | joint of the arm, angles of `mk3/out/unfold.json`, speed of the recording | |
| `pack` | 2.4 | close: a battery pack with its cells slides in; when it is in, the light lines come on (true: both packs feed the bus from which the 12 V converter is fed) | line of the pack in `sequence.json` | |
| `mast` | 2.5 | in reserve: the mast goes up on its rack | lift of the mast, the pinion turns with it | |
| `clear` | 3.6 | closed robot on the floor, tread and covers turn clear, arms unfold and wheels turn, shell comes back | physics recording (`takes.py`) | "Shell shown transparent" |
| `section` | 2.5 | a plane goes through the robot, true cut of the CAD | nothing moves but the plane | "Section through the axle" |

## Rules
- Counted, not claimed: numbers in captions come from `parts.json`.
- 0 pairs of parts through each other in every shot (steps of 1.5 mm), nothing through floor or furniture; what lies on the floor touches it (0.5 mm) and is stable (centre of mass over the contact).
- Nothing is placed by hand: a rule places it, so that all of it can be made again after a change of the CAD.

## How
All in `mk3/demo/film`. `ROBOT` is a folder with everything about one state of the CAD: robot.glb, robot.json, parts.json (robot_parts.py), sequence.json (cad/sequence.py of the same CAD), robot_layout.json, robot_build.json.
1. `<Python of the CAD> tools/robot_parts.py <ROBOT>`: about 10 minutes, 2 GB.
2. `ROBOT=.. python3 tools/robot_layout.py draw`: 1 minute; ends with an error if a part is missing, tips over or touches another. `items.pkl` in the folder is its cache: delete it when robot.glb is new.
3. `ROBOT=.. python3 tools/robot_build.py`: plan of the assembly, held against every other part (about 6 minutes on one core, twice that when the machine is full; `free`: without looking for collisions; `TALK=1`: prints every piece). `order.json` in the folder: where the
   sequence does not list something (cables, pads, labels), its place in the order; made again by itself when the CAD changes. Then `robot_build.py check 1.5 <cores>`: the proof, every pair, faults in `build_faults.json`. If there are any: `robot_build.py mend`, then `check` again, until there are none. Then `ROBOT=.. python3 tools/robot_cut.py`: times and camera of the assembly from the plan, written into `tools/film_robot.json`.
4. `ROBOT=.. FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> --scale .667 --samples 64`; then `finish.py view`. `-- verify <shot> --every 2`: verify.py's own check on these shots (not `parts` and `assembly`, they have their proof in 2 and 3).
What a shot can ask for stands at the head of `robot_shots.py`. Work lamps: `"lamps"` in the shot. The middle of the robot is black on black: it gets its shape from large soft boxes that it reflects (one near the camera, one where a mirror in the robot's plane would show it).
