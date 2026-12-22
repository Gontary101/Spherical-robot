# Demo world: state on 22 December, 16:00 UTC (lead of the environment)
1. **J3b is the state to freeze** (square, lobby, workshop). It is J3 plus small repairs (poster frames, tape roll, papers in the bin, stickers, mended plaster on side walls). J3: check_overlap PASS (504 objects), check_loose PASS (119 runs, deepest 0.20 mm), 14 views and WIDE rendered at 192 samples. Result of J3b: see the end.
2. Build and render everything: `cd mk3/demo/world; bash tools/joint.sh out/j` (python = Blender 5.0.1; prep 2 min, build 9 min, 60 to 85 s per picture at 192 samples on a T4, 3.8 GB of graphics memory). `prep.py` makes every intermediate file from the downloads: tested in an empty copy. Copy `dressing.json` and `out/visible.npz` of that build back, then `python3 check_overlap.py` (parallel, 1 to 3 min), `python3 check_loose.py` (6 min), `<bpy python> check_selfcut.py out/campus.blend`. All three end with RESULT PASS or FAIL. Grade a picture: `<film python> tools/grade.py out.jpg 1920 x.exr`; inside views `EV=1.0`.
3. check_overlap begins with "0 state": hashes of layout.py, shapes.json, setts.npz, settled.json, dressing.json at build time and now. If one differs nothing is compared and the result is FAIL: build again.
4. Stairs: 7 risers of 128.6 mm, treads 320 mm, first riser x 7.58, last x 9.50 (`layout.NSTEP, RUN`; everything else follows: cheeks, rails, joints, slabs at the foot, litter, physics).
5. Files, lead: `layout, ground, litter, prep, assets, bl, units, shapes, build_scene, shots, export_visible, check_*, quarter, terrain, studio, campus.py`. Town: `town, facades, sky, town_quarter, fronts/`. Nature: `green, wind` (`garden.py`, plants of the park, is not in the build). Things: `lobby, props, props_art, street_things, stalls`.
6. `campus.robot()` (class Waking): sleeping things that are touched wake up; a drive that touches nothing is identical with and without it. **A wheel on a loose thing (cone, parcel, chair) keeps a hard contact**, not the soft tread of `model.tread_law`: with it the wheel sank in by up to 12 mm. The motion is right, the forces there are too high and are not loads to calculate parts with. Recordings in which a wheel touches a loose thing, made on 22 December between 13:27 and 14:36, should be made again.
7. LOOK is "AgX - Medium High Contrast", EXPOSURE -0.25. The film reads both from layout.py. Lane and passage lie in shade: about +0.8 EV, constant within the shot.
8. WIDE: camera (-5.4, 2.6, 3.5) to (10.0, -1.6, 1.86), 24 mm, f/8, from the house across the street. Not the hill: from there one looks at walls in shade.
9. Named exceptions, printed by the checks: pins through the notices on the board (4 mm), film of chalk on the slate (0.08 mm).

## Quarter (zebra crossing, market lane, passage)
- `terrain.py` (ground, cuts its openings out of ground.py's meshes), `town_quarter.py`, `stalls.py`, all in build_scene.py by default; the square alone: `--only ground,town,lobby,things,street_things,props,green,litter,wind,studio`.
- check_overlap compares lane and passage with `quarter.solids()` up to 1.1 m over the ground (the robot is 0.64 m high). New solids: feet, setts and sand behind the site fence, goods on the stalls, plinths. All missions are still possible.

## Open
- `town.walls(coll)`: smaller stones, gaps under the coping of the stair cheeks; `ground.walls` stays.
- Wind clip with the cost per frame; `wind.py check` on the final `fall.npz` and all recordings.
