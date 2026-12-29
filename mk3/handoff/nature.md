# Nature and wind: handoff (22 Dec, 14:05 UTC)

This development record predates the [delivered film](film_edition.md). The scene assembly process is documented in [world notes](world.md).

## At the time of this study
22 December, 20:35 UTC. Finished, no owner at work. Trees, ivy, leaves on the ground, wind (`demo/world/green.py`, `wind.py`) are part of the frozen town J8 (world.md, "Now"): do not touch them until the film is rendered.
- Added for J7 (23 December, by the lead): bushes behind the park wall (`green.undergrowth`, scan shrub_02), 410 of 3271 shoots of the two trees at the entrance cut where they stood in the light of the sign (`wind.clear_sprays`).
- Changed for J8 (23 December, by the lead): the same bushes are lower and denser, light goes through their leaves, a second plant stands in each hole (`green._dense, _through, _twin`); a leaf goes down with the place on the twig where it grows.
- Free to go on: only `garden.py` (plants of the park behind the library; off, no film camera sees it). After new recordings run the leaf check again: `cd mk3/demo/film && python3 leaves.py <fall.npz of the build>`.
- Build and look: the commands under "Now" in `world.md`; plants alone: `cd mk3/demo/world && $P build_scene.py --only ground,green,wind --out out/g.blend`.

**In place** (`demo/world/green.py`, `wind.py`): trees, planters, park across the street, ivy, loose leaves, valances, wind. Seen in J2 at 1080p. For J3 changed after that: denser crowns, turned leaves yellow, valances 0.8 mm from the bar. green.py built whole here at 13:30; the last change of wind.py (valances) ran only with town.build.
**Film**: after `frame_set(k)` call `wind.pose(scene, t)`, t = film time in s, 24 fps assumed. Never save a scene after posing. For blur switch `use_motion_blur` on for objects with "rig" or "fly" and the plant libraries (names in `nature_dev/nw.py`). blender_film.py does not call pose() yet: without it plants stand still.
**Leaf check**: `python3 wind.py check` (film.json, `fall.npz` in world/) writes `fall_out.json`; pose() hides those leaves. Run on kerb, ramp, push, getup with my fall.npz: 1 of 123 (fly_110, ball in "push"). Must run again with the fall.npz of the frozen build and when "round" and "stairs" are recorded.
**Never measured**: seconds per frame with wind on the GPU, memory, the 1.5 s clip. Here pose() takes 0.1 to 1.3 s of processor per frame. `nature_dev/nw.py <out> <blend> "wind;9.4,2.4,2.1;4.2,-5.6,1.9;26" 13.0 1280 720 48 18` does both (written, never run), `clip.py` makes the mp4.
Not compared with photographs: bark, park trees; only crowns were (c5, c6).

## Park behind the library (`demo/world/garden.py`), off, not in the film
Switch: `GARDEN=1`; without it build() does nothing. It is not in ALL of build_scene.py: put "garden" after "terrain" and before "wind".
Done: the 11 trees of quarter.py (different age by height and crown), 13 bushes of 3 stems at the garden walls and the fence, lawn in three levels round the way NEAR (30,000 sods), clover, daisies, long grass at stems, walls, benches and brook, reeds, 20,500 leaves under crowns, in rows and at edges. Density comes from park.png, paths stay free (leaves 0.45 m, grass 0.55 m from the middle line). 1.16 million unique polygons, build 47 s. Roots checked by ray against the drawn ground (up to 3000 per kind): all 2 mm or more below it except one kind (lawn_middle, worst +1.2 mm at the bank); no stem hovers. Alone with stand-in walls: `nature_dev/garden_stage.py out.blend`; two small pictures seen here, none on the GPU.
Missing: 1. NEAR, R_NEAR, R_MID follow one camera on the hill: for another camera or a game put the levels round the player. 2. Bush stems have no collision shape and are not in quarter.py; stems of young trees are thinner (0.11 to 0.19 m) than their 0.19 m cylinder: agree sizes with the lead. 3. Trees stand singly, not in groups: needs new places in quarter.py. 4. check_overlap, check_loose and wind.build never ran with the park (names garden_*, lawn_* are unknown to export_visible); shoots were not tested against walls. 5. Library and houses shade the western half from 27 degrees of sun: true, but dark in the picture.
Next: put it in, run the checks, look at 1080p, then grass against a photograph.
The former `nature_dev/` test stages, crops and scratch launchers are available under `mk3/demo/world/` in `b0fda62`.
