# Demo world: state on 22 December, 14:00 UTC (lead of the environment)
1. J2 (files of 13:10 UTC) built and rendered on the T4, 12 views: check_overlap 0 overlaps, 0 invisible obstacles; check_loose PASS (119 runs, deepest 0.20 mm). J3 = J2 + new stairs, setts, road cracks, LOOK; it is the state to freeze (result below when it is there).
2. Build and render everything: `cd mk3/demo/world; bash tools/joint.sh out/j` (python = Blender 5.0.1; 9 min + 25 s per picture at 64 samples, 60 s at 192, 3.8 GB of graphics memory). Copy `dressing.json` and `out/visible.npz` of that build back, then `python3 check_overlap.py`, `python3 check_loose.py`, `<bpy python> check_selfcut.py out/campus.blend`. Grade a picture: `<film python> tools/grade.py out.jpg 1920 x.exr`; inside views `EV=1.0`.
3. The check begins with "0 state": hashes of layout.py, shapes.json, setts.npz, settled.json, dressing.json at build time and now. If one differs nothing is compared and the result is FAIL: build again.
4. Stairs: 7 risers of 128.6 mm, treads 320 mm, first riser x 7.58, last x 9.50 (`layout.NSTEP, RUN`; everything else follows: cheeks, rails, joints, slabs at the foot, litter, physics).
5. Files, lead: `layout, ground, litter, prep, assets, bl, units, shapes, build_scene, shots, export_visible, check_*, quarter, terrain, studio, campus.py`. Town: `town, facades, sky, town_quarter, fronts/`. Nature: `green, wind` (`garden.py`, plants of the park, is not in the build). Things: `lobby, props, props_art, street_things, stalls`.
6. `campus.robot()` wakes sleeping things that are touched (class Waking); a drive that touches nothing is identical with and without it (difference 0.0 after 3 s).
7. LOOK is "AgX - Medium High Contrast", EXPOSURE -0.25: things in the shade keep their drawing. The film reads both from layout.py.

## Open
- Quarter, for the film's shots lane and passage only: `terrain.py` (ground, cuts its openings out of ground.py's meshes), `town_quarter.py`, `stalls.py`; never built together with the square yet, never checked against `quarter.solids()`.
- WIDE is a view over the square from the first floor across the street (the hill looks into shaded walls).
- `town.walls(coll)`: smaller stones, gaps under the coping of the stair cheeks; `ground.walls` stays.

## Next steps
1. J3: three checks to PASS, name the commit, 14 views at 192 samples with a list of faults per view.
2. Build with terrain, town_quarter and stalls; look at lane and passage; check them against the solids.
3. Wind clip with the cost per frame; `wind.py check` on the final `fall.npz` and all recordings.
