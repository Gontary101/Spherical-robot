# Demo world: state on 23 December, 01:05 UTC (lead of the environment)

## Now
23 December, 06:30 UTC. "J5", "J6" are built states of the whole town. J5 (commit e562170, packed scene sha1 bffe251d...) is good for drafts only. **J6 replaces it: commit 8b5924b, packed scene sha1 ce800897e80c4f71414fbb81e2e5800b00904d91.**
- Every check passes on J6: overlaps 0, hanging things 0, surfaces outside their collision shape 0, cuts 0, openings seen by a film camera 0.
- J6 closes every opening in the ground that a film camera can see (J5 had 16, found by one look from straight above every 3 cm) and everything that hung in the air: every single piece touches what carries it (1 mm lying, 3 mm fixed; new `check_pieces.py`).
- Also new: wet paper on the ground, label on the parcel, notice at the desk, print on the market's bags, concert poster on its wall, darker trees behind the lane.
- Unchanged against J5, compared by checksum: every leaf, stone, cigarette end and loose thing, all collision shapes but the poster (1 row of dressing.json). Two recorded drives, computed again with J6's shapes, are equal to the last digit.
- Football: until 22 Dec 21:55 a spinning ball wobbled in flight and gained energy while rolling. Cured in campus.py. Older recordings and trials with a rolling ball do not count.
- Graphics card: an L4 replaces the T4 (23 s a town frame instead of 62 s, a quarter fewer units). Tested from an empty machine: `colab new -s speed --gpu L4`, `handoff/tools/bare.sh speed ready`, 2 to 4 minutes later both scene files and Blender are there (first version run from a really empty machine; the present, faster one only rehearsed, twice, in an empty folder of a machine in use). Table and way: `handoff/tools/README.md`.
- **J7, pictures only, is built and being checked (06:30 UTC)**; J6 stays the pinned scene of the film until this line says otherwise. Five collision shapes that no longer have a picture go out (coat, scarf, bag, apple, bell; 23 Dec 07:40), no other changes, every leaf, stone and loose thing stays where it lies. New: walls stone by stone with real corners (`oldwall.py`), ramp of broomed concrete, irregular shelves, damp margins of puddles, panes that lean each its own way, curtains, traces on posts and papers behind the desk, a leaning bicycle, mortar in the wide joints (`traces.py`), bushes in the park, sand in the joints of the crossing, zebra worn in the wheel tracks, readable street name.
- Cloth by simulation (`drape.py` computes, `drape.npz` keeps the shapes): jacket on its loop, two car covers, cloths of the three stalls. Scarf and tote bag did not come out well: left out for good.
- New check `check_depth.py`: whole mesh against whole mesh for everything new or moved in J7, limit 1 mm apart from what is set in on purpose, each named with its reason in the file. Last run: 6 too deep, cured since, not run again yet.
- Next: freeze J7 with its hash, twelve pictures for the second blind test.
- From a clone to one finished picture (Linux; NVIDIA card with 6 GB or, much slower, the processor; 1.8 GB of scans; then 2 min for the textures, 6 to 9 min for the scene, 65 to 85 s a picture on a T4, a third of that on an L4). Not run on a bare machine as one piece yet, each step by itself:
```bash
export MK3_VENV=~/bpyenv P=~/bpyenv/bin/python; cd mk3/demo && bash cloud/setup.sh && cd world
$P shots.py out/t 'zebra;2.2,-14.6,0.5;0.4,-18.0,0.45;32;4' 1920x1080 192      # name;camera;target;lens mm;f-stop   ->  out/t/zebra.exr
BPY=$P $P tools/grade.py out/t/zebra.jpg 1920 out/t/zebra.exr
```

## State
1. **J6 is the state to freeze** (square, lobby, crossing, lane, passage; 652 objects, 11.2 million triangles). All files: commit 8b5924b. Hashes: layout 844c522c4bb3, shapes 02f7babcaeca, setts 19e27c9e816a, settled fb7268192edc, dressing 0eaabea6ae8c.
2. Build and render everything: `cd mk3/demo/world; bash tools/joint.sh out/j` (python = Blender 5.0.1; prep 2 min, build 9 min, 60 to 85 s per picture at 192 samples on a T4, 4.4 GB of graphics memory). `prep.py` makes every intermediate file from the downloads. **It never writes setts.npz** (the physics uses it): it compares and stops when another machine decodes the scans differently; `python prep.py setts!` writes it on purpose. One file with all pictures inside: `python tools/pack.py in.blend out.blend` (1.3 GB), for it `cloud/setup.sh python` is enough.
3. Checks, all end with RESULT PASS or FAIL. Copy `dressing.json` and `out/visible.npz` of the build back first.
   - `JOBS=3 python3 check_overlap.py` (5 min, 4 GB): objects through each other, hovering, picture against collision shapes in square, lane, passage and crossing, invisible obstacles, ground with air under its edge (as the dock ramp had). It starts with the hashes: if one differs, build again.
   - `python3 check_loose.py` (10 min): the robot drives into every loose thing. `python3 check_ball.py` (1.5 min): the football at a wall, dropped, at rest and kicked at the robot.
   - `python3 check_pieces.py` (3 min): every connected piece of every mesh must be held from the ground up; 1 mm for what lies, 3 mm for what a bracket or screw holds. House fronts further than 60 m, leaves and grass are left out; named in the check: roof tiles, shutters, flowers of the window boxes.
   - `<bpy python> check_selfcut.py x.blend` (1 min).
   - `<bpy python> check_depth.py x.blend [objects]` (7 min on 2 processors): how deep new or moved things reach into anything else, every mesh against every mesh; what is set in on purpose stands with its reason and its limit in PURPOSE.
   - `<bpy python> check_holes.py x.blend` (3 min and more, no rendering): rays from all film cameras and from every 5 m where the robot can stand; open joints, missing faces, faces wound the wrong way round; and the ground from straight above every 3 cm (`python3 check_holes.py ground out/visible.npz`, 4 min, by itself). `DETAILS=1` lists the places.
4. Grade a picture: `<film python> tools/grade.py out.jpg 1920 x.exr`; inside views `EV=1.0`.
5. Stairs: 7 risers of 128.6 mm, treads 320 mm, first riser x 7.58, last x 9.50 (`layout.NSTEP, RUN`; everything else follows: cheeks, rails, joints, slabs at the foot, litter, physics).
6. Files, lead: `layout, ground, litter, prep, assets, bl, units, shapes, build_scene, shots, export_visible, check_*, quarter, terrain, studio, campus.py`. Town: `town, facades, sky, town_quarter, air, fronts/`. Nature: `green, wind` (`garden.py`, plants of the park, is not in the build). Things: `lobby, props, props_art, street_things, stalls`.
7. `campus.robot()`: use it for every filmed run. Sleeping things that are touched wake up; steps in which a loose thing would sink in deeper than 0.2 mm are made again in short steps. **A wheel on a loose thing (cone, parcel, chair) keeps a hard contact**, not the soft tread of `model.tread_law`: the motion is right, the forces there are too high and are not loads to calculate parts with. **The football** has a real spring of 52 N/mm while it moves (0.78 of the speed back at a wall, pressed in 2.2 mm for every m/s, 9 ms): no film frame into the moment of a hit. The spring is an assumption for a real football, not a measured one.
8. LOOK is "AgX - Medium High Contrast", EXPOSURE -0.25. The film reads both from layout.py. Lane and passage lie in shade: lane +1.6 EV, passage +1.2 EV, constant within the shot (sky and lit wall still have drawing).
9. WIDE: camera (-5.4, 1.8, 3.8) to (10.0, -0.8, 1.68), 24 mm, f/8, from the house across the street. Not the hill: from there one looks at walls in shade.
10. Named exceptions, printed by the checks: pins through the notices on the board (4 mm), film of chalk on the slate (0.08 mm), the soil in the kerb joints in which the stones of the crossing stand (48 mm).

11. **Condition for every new shot (from J7 on): no wheel and no arm touching an old stone wall in the picture.** The stones of `oldwall.py` have real depth, the collision face in front of them is flat: nothing stands out of it, but the stone lies up to 31 mm behind it (middle about 24 mm on the terrace walls, 12 to 20 mm at the ramp and the stairs). A robot that leans on such a wall would stop 1 to 3 cm in front of what the camera sees. No shot of the film does that.

## Quarter (zebra crossing, market lane, passage, yard)
- `terrain.py` (ground, cuts its openings out of ground.py's meshes), `town_quarter.py`, `stalls.py`, all in build_scene.py by default; the square alone: `--only ground,town,lobby,things,street_things,props,green,litter,wind,studio`.
- check_overlap compares lane and passage with `quarter.solids()` up to 1.1 m over the ground (the robot is 0.64 m high). All missions are still possible. The ramp of the loading dock is solid down to the yard (`dock_ramp_core*`), its surface is unchanged.

## Open
- Limit for the camera: the cheese shop is good as background only. Its jars and cheeses are too regular for a close view.
- Yard, dock, workshop and park have collision shapes but no picture beyond ground, trees and rear walls. No film camera sees them.
- `town.walls(coll)`: smaller stones, gaps under the coping of the stair cheeks; `ground.walls` stays.
- Open ground that no film camera sees (check_holes names each with its reason on every run): behind the garden wall across the street, back yards north and south, bed of the brook in the park, corridor behind the lobby, 1 to 15 mm behind some wall faces. People who walk there would see some of them. A new camera: run check_holes again. The pumpkins of stall 2 have their corners in the wrong order (right in the picture).
- Wind clip with the cost per frame. `wind.py check` on J5's leaves (J6's are the same): 124 loose leaves, none left out for the 4 recordings that exist; again when the others exist.
