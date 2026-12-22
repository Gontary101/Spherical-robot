# Demo world: state on 22 December, 10:50 UTC (lead of the environment)
1. State J1 (all files of 10:31 UTC, `town_new.py` in place of `town.py`) built without error on the T4 and rendered: 24 views in `world/tools/views.txt`, 22 to 25 s each at 1920x1080 / 64 samples, 3.8 GB of graphics memory. Best three: `world/pictures/`. Town has since moved it to `town.py`.
2. Build and render everything: `cd mk3/demo/world; bash tools/joint.sh out/j1` (python = Blender 5.0.1, about 8 min + pictures). Grade: `<film python> tools/grade.py out.jpg 1920 out/j1/walk.exr`, inside views with `EV=1.8`. Then `python3 check_overlap.py` and `python3 check_loose.py` with the `dressing.json` of the same build.
3. Files, mine: `layout, ground, litter, prep, assets, bl, units, shapes, build_scene, shots, export_visible, check_*, quarter, terrain, studio, campus.py`: whole. Town: `town, facades, sky, fronts/` (7 MB, must be in git). Nature: `green, wind`. Things: `lobby, props, props_art, street_things` (`props.py` changed at 10:46 after J1, not built jointly yet).
4. `settled.json`, `dressing.json` belong to J1 (campus.py reads both; nothing moved by more than 0.2 mm). `fall.npz` is made by the build. `cloth.py` is gone on purpose, `cloth.npz` can go.
5. NOT PROVEN YET: `litter.py` after J1 (each leaf is now tested against the ground and lifted), terrain.py (builds, 14 s; never seen in a picture), check_loose and parts 3 and 4 of check_overlap on J1.

## Open faults (check_overlap on J1: 24 overlaps, 7 hovering, so FAIL)
- Town: feet of the fronts 44 mm inside the paving (n0, n1, cafe, se0-2, w0, w1); cafe x south_wall and x main_building; lobby_shell x main_building; eaves ne0/ne1, w3/w4, w4/w5; the two cafe awnings cross at x 14.0-15.5; far_0-3 hover 13.6 mm; church has nothing under it (hidden). Roller door at the street end flickers (moire), slit under house_w0, plinths too clean.
- Nature: valance_0/1/2 touch awnings and fronts by 10-18 mm; ivy_park_runners 0.9 mm in the pavement; ivy_terrace_runners 21 mm off the wall; ivy on the park wall too black; leaves of the square trees all one size and green.
- Mine: 2 leaves 1 mm in the slabs (fixed in code, see 5); asphalt cracks a little too even; `ground.walls` are single scan stones as a stopgap until `town.walls(coll)` is released by town.
- Damp stretches on the robot's way (its physics uses dry friction): 1.3 m at (8.1..9.3, -1.2), 1.6 m at (15.4..16.9, -1.5), on the ramp 3.0 m at (10.1..13.0, 3.6), 0.4 m at (16.9, 0.9).

## Who owes what
- Town: the overlaps above, dirt on plinths and awning, `walls()`. Nature: valances, ivy, leaf sizes, cost of the wind per frame. Things: `check_selfcut.py` result (parts of one object through each other), joint check of parasols and chairs 41-61. Coordinator: word for the new stairs.

## Next three steps
1. Fix the overlaps, build J2 with `tools/joint.sh`, both checks to PASS, then that commit is the one to pin for the film.
2. The 14 film views (first `f_*` and `studio_*` lines of views.txt) at 192 samples, fault list per view; report the damp stretches with them.
3. Stairs with 7 risers: `layout.NSTEP, RUN = 7, 0.32 or 0.34`, then `prep.py marks street`, `campus.py` settle, build, checks. Quarter: `terrain.build` into the scene for the wide shot, park, lane (`quarter.json` unchanged except the brook bed).
