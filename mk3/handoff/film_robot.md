# Film, section "the robot": how it is built and how its parts work together

## Now
23 December 2026, 13:55 UTC. **Order and rhythm approved by the owner on v1, 23 Dec** (passed on by the coordinator): `parts` 3.0 s, `assembly` 9.0, `drive` 2.2, `arm` 2.6, `pack` 2.4, `clear` 3.6, `section` 2.5; 25.3 s in all, no sound. In the assembly the moments of v1 stay too (seconds of the shot): everything lies still until 0.10, robot in its units 2.10, hemisphere on at 4.70, last part on at 7.64, touches the floor at 8.54, end 9.0; `tools/robot_cut.py` (WAY) ties every new plan to them. v1: scratchpad `robotfilm/robot_section_v1.mp4`.
- **The rule for being done** (owner and coordinator, 23 Dec): one draft (v2), one correction, final on the frozen robot. A part through another by more than 0.3 mm is mended in one round; what still does not come in cleanly comes in joined to its neighbour (`joined.json`); overlaps below 0.3 mm are listed (`touches`), not mended.
- **Where v2 stands.** The CAD is h9F now (commit 5e5b289, 1246 parts), scratchpad `robotfilm/h9f/`: robot, list of parts and sequence made in one run (0 stuck, fingerprints agree); layout 0 faults, 1069 pieces, 4.40 x 2.48 m. Plan and proof are running on speed. A last small change of shape (h9G: one screw of each belt panel) comes; final frames only on that one.
- **Close views** are at 0 with the CAD of 11:09 and the recording of c6: `drive`, `arm`, `pack` every third frame, `clear`, `section` every sixth. They are on the card as a draft since 13:46 (folder `robotfilm/ver1/`). For the final every frame is checked again on the frozen CAD.
- **Exploded pictures for the owner:** `tools/robot_apart.py` (needs the plan, not its proof): every piece hangs free on its own line of the plan, in the order of the build, and this one pose is checked with all pairs. Trial with the CAD of 11:09: 961 pieces, 0 through each other. It writes `film_apart.json` with two shots (`r_apart_front`, `r_apart_rear`, 2560 x 1440) into ROBOT.
- **Order of the CAD:** glued, riveted and pressed parts move with their part as units in sequence.json since h9F; the mast box leaves downwards with 18 parts (found here with the first proofs).
- **Layout:** rings and arcs about the wheels' axis lie in each other round their real middle (`Desk.round`); the longer arches, light lines and strips of h9F had lain across other parts.
- **Light:** `r_assembly` has nets (`"house"`) over the door's sky (25 %) and the window (60 %) from 1.7 to 8 s: about 0.6 of a stop less at the left edge, computed from single lights, not yet seen in a picture. `r_drive` has `side_soft` at 35 %: that light alone burned out the two upper spokes. To be looked at in the draft: these two, the black stand of `arm`, the dark right third of `pack`.
- **In the film:** `film.json` reads `tools/film_robot.json`; render.py, here.sh and verify.py hand over to `robot_shots.py`. Proofs of layout and plan: `ROBOT/robot_proof.json`, asked for by `robot_shots.proof(s)`; no proof or one of other files: NOT CHECKED (exit 3). A shot with "until" stops when `robot_build.json` is missing (it would show cables that are laid later).
- **Day of the freeze:** `tools/robot_section.sh new` makes robot, list of parts and sequence in one run, compares their checksums (`tools/robot_of.py`, stops when they differ), then layout, plan, proof, mending, joining, camera. About 45 minutes of computing, 60 to 65 with a second round; waiting for lanes is extra. `PARTS=3 CORES=2`: the proof as three jobs at the same time; `BEGIN=3 .. plan`: from the plan on; `PROOF_ON=<machine>`: the proof elsewhere. Step 1 of `new` has run through with h9F (508 s of computing).
- **Pictures:** the film agent's list of jobs runs `film/block/section.cmd`: close views, then parts and assembly if `ASSEMBLY.ready` lies beside it.
- **Decided:** one place and height for the robot from the first part to the last, openly a device of the film (no stand in the assembly); soft touch-down at the end from the physics recording. `mast` is a spare, not in the film. Cables may lie bent in place, but go through nothing.
- **How updated:** by hand after every result; times are UTC.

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
2. `ROBOT=.. python3 tools/robot_layout.py draw`: 1 minute; ends with an error if a part is missing, tips over or touches another. `check`: only looks at what is there.
3. `ROBOT=.. python3 tools/robot_build.py`: plan of the assembly, held against every other part (about 7 minutes on one core, twice that when the machine is full; `free`: without looking for collisions; `TALK=1`: prints every piece). `order.json` in the folder: where the
   sequence does not list something (cables, pads, labels), its place in the order; made again by itself when the CAD changes. Then `robot_build.py check 1.5 <cores>`: the proof, every pair, into `robot_proof.json`. If it has faults: `robot_build.py mend`, then `check` again (it only holds the pieces with a new way against the others), until there are none. Then `ROBOT=.. python3 tools/robot_cut.py`: times and camera of the assembly from the plan, written into `tools/film_robot.json`.
   All of it in one go: `tools/robot_section.sh` (ROBOT=.. for another folder than mk3/out). Exit codes everywhere: 0 clean, 1 something found, 3 not checked.
4. `ROBOT=.. FILM=tools/film_robot.json $BPY robot_shots.py -- still <shot> <frame> --scale .667 --samples 64`; then `finish.py view`. `-- verify <shot> --every 2`: verify.py's own check on these shots (not `parts` and `assembly`, they have their proof in 2 and 3).
What a shot can ask for stands at the head of `robot_shots.py`. Work lamps: `"lamps"` in the shot. The middle of the robot is black on black: it gets its shape from large soft boxes that it reflects (one near the camera, one where a mirror in the robot's plane would show it).
