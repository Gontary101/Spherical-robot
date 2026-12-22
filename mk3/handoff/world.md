# Demo world: state on 22 December, 20:00 UTC (lead of the environment)

## Now
22 December, 22:05 UTC. "J5", "J6" are built states of the whole town. J5 (commit e562170, sha1 of the packed scene bffe251d...) is good for drafts only; J6 replaces it.
- J5 is NOT without holes, as this note said before: a finer check (one ray every 3 cm from straight above) found 17 openings in the ground that film cameras can see, the largest a slit of 15 mm along the terrace wall. The cures are in the sources: joints of steps, cheeks and walls, strips of paving, foot of the passage.
- Changed for J6 as well: wet paper on the ground, label on the parcel, notice at the desk, print on the market's bags, darker trees behind the lane.
- Football: until 22 Dec 21:55 a spinning ball wobbled in flight and gained energy while rolling. Cured in campus.py, check_ball.py now looks at both. Older recordings and trials with a rolling ball do not count.
- 23:45 UTC: new check `check_pieces.py` (every single piece must touch what carries it) found hanging pieces in the test builds (jar lids, heather, coping stones, bench and bin parts); cured. Running: last build of J6 on the rented card. Next: raster must fail on J5 and pass on J6; leaves, stones and loose things equal by checksum; overlap and cuts; pictures of both states side by side; then hash and checksum here and to the film.
- Blocked by: nothing.
- From a clone to one finished picture (Linux; NVIDIA card with 6 GB or, much slower, the processor; 1.8 GB of scans; then 2 min for the textures, 6 to 9 min for the scene, 65 to 85 s a picture on a T4). Not run on a bare machine as one piece yet, each step by itself:
```bash
export MK3_VENV=~/bpyenv P=~/bpyenv/bin/python; cd mk3/demo && bash cloud/setup.sh && cd world
$P shots.py out/t 'zebra;2.2,-14.6,0.5;0.4,-18.0,0.45;32;4' 1920x1080 192      # name;camera;target;lens mm;f-stop   ->  out/t/zebra.exr
BPY=$P $P tools/grade.py out/t/zebra.jpg 1920 out/t/zebra.exr
```

## State
1. **J5 is the state to freeze** (square, lobby, crossing, lane, passage; 647 objects, 11.2 million triangles). All files: commit e562170. Hashes: layout 844c522c4bb3, shapes 02f7babcaeca, setts 19e27c9e816a, settled fb7268192edc, dressing 5bb6c39e19de.
2. Build and render everything: `cd mk3/demo/world; bash tools/joint.sh out/j` (python = Blender 5.0.1; prep 2 min, build 9 min, 60 to 85 s per picture at 192 samples on a T4, 4.4 GB of graphics memory). `prep.py` makes every intermediate file from the downloads. **It never writes setts.npz** (the physics uses it): it compares and stops when another machine decodes the scans differently; `python prep.py setts!` writes it on purpose. One file with all pictures inside: `python tools/pack.py in.blend out.blend` (1.3 GB), for it `cloud/setup.sh python` is enough.
3. Checks, all end with RESULT PASS or FAIL. Copy `dressing.json` and `out/visible.npz` of the build back first.
   - `JOBS=3 python3 check_overlap.py` (5 min, 4 GB): objects through each other, hovering, picture against collision shapes in square, lane, passage and crossing, invisible obstacles, ground with air under its edge (as the dock ramp had). It starts with the hashes: if one differs, build again.
   - `python3 check_loose.py` (10 min): the robot drives into every loose thing. `python3 check_ball.py` (1.5 min): the football at a wall, dropped, at rest and kicked at the robot.
   - `<bpy python> check_selfcut.py x.blend` (1 min).
   - `<bpy python> check_holes.py x.blend` (3 min and more, no rendering): rays from all film cameras and from every 5 m where the robot can stand; open joints, missing faces, faces wound the wrong way round. `DETAILS=1` lists the places.
4. Grade a picture: `<film python> tools/grade.py out.jpg 1920 x.exr`; inside views `EV=1.0`.
5. Stairs: 7 risers of 128.6 mm, treads 320 mm, first riser x 7.58, last x 9.50 (`layout.NSTEP, RUN`; everything else follows: cheeks, rails, joints, slabs at the foot, litter, physics).
6. Files, lead: `layout, ground, litter, prep, assets, bl, units, shapes, build_scene, shots, export_visible, check_*, quarter, terrain, studio, campus.py`. Town: `town, facades, sky, town_quarter, air, fronts/`. Nature: `green, wind` (`garden.py`, plants of the park, is not in the build). Things: `lobby, props, props_art, street_things, stalls`.
7. `campus.robot()`: use it for every filmed run. Sleeping things that are touched wake up; steps in which a loose thing would sink in deeper than 0.2 mm are made again in short steps. **A wheel on a loose thing (cone, parcel, chair) keeps a hard contact**, not the soft tread of `model.tread_law`: the motion is right, the forces there are too high and are not loads to calculate parts with. **The football** has a real spring of 52 N/mm while it moves (0.78 of the speed back at a wall, pressed in 2.2 mm for every m/s, 9 ms): no film frame into the moment of a hit. The spring is an assumption for a real football, not a measured one.
8. LOOK is "AgX - Medium High Contrast", EXPOSURE -0.25. The film reads both from layout.py. Lane and passage lie in shade: lane +1.6 EV, passage +1.2 EV, constant within the shot (sky and lit wall still have drawing).
9. WIDE: camera (-5.4, 1.8, 3.8) to (10.0, -0.8, 1.68), 24 mm, f/8, from the house across the street. Not the hill: from there one looks at walls in shade.
10. Named exceptions, printed by the checks: pins through the notices on the board (4 mm), film of chalk on the slate (0.08 mm), the soil in the kerb joints in which the stones of the crossing stand (48 mm).

## Quarter (zebra crossing, market lane, passage, yard)
- `terrain.py` (ground, cuts its openings out of ground.py's meshes), `town_quarter.py`, `stalls.py`, all in build_scene.py by default; the square alone: `--only ground,town,lobby,things,street_things,props,green,litter,wind,studio`.
- check_overlap compares lane and passage with `quarter.solids()` up to 1.1 m over the ground (the robot is 0.64 m high). All missions are still possible. The ramp of the loading dock is solid down to the yard (`dock_ramp_core*`), its surface is unchanged.

## Open
- Yard, dock, workshop and park have collision shapes but no picture beyond ground, trees and rear walls. No film camera sees them.
- `town.walls(coll)`: smaller stones, gaps under the coping of the stair cheeks; `ground.walls` stays.
- Two spots of open soil in the park, 26 m behind its wall, and one 19 m beyond the east end of the lane: seen by no film camera, named by check_holes. The pumpkins of stall 2 have their corners in the wrong order (right in the picture).
- Wind clip with the cost per frame. `wind.py check` on J5's leaves: 124 loose leaves, none left out for the 4 recordings that exist; again when the others exist.
