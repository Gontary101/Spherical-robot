# Sky, light, distance, town, air, workshop

## Now
State 22 December 2026, 20:25 UTC. All paths below are in `mk3/demo/world/` unless another folder is named.
- **Works, town:** `town.py, sky.py, facades.py, town_quarter.py` are frozen in world J5 (commit e562170). Joint pictures of J4 looked at: lane, passage, crossing, WIDE, no open fault of the town. T4, 1920x1080, 192 samples: 62 to 82 s, 4.4 GB of graphics memory.
- **Works, air:** `air.py` (motes in the picture, mist as a picture of its own per frame, mixed in when grading). Built into `../film/blender_film.py` and `../film/finish.py` by the film's owner. Strength decided: 0.8 outside, 0.6 in the lobby, none in "wide" and in the workshop.
- **Air, price measured on the T4:** mist picture (half size, 16 samples) 8.1 to 10.0 s; motes about 0.3 s; the picture after a mist picture about 5 s longer. Limit: 10 s in all.
- **Running:** measurement of `air.WAIT = True` (mist stays in the scene, switched off), which may save those 5 s. If it does not: 8 samples or a third of the size. After that the line "air.py is final" goes to the film's owner; until then no final frame of a town shot may start.
- **Next:** `workshop.py`, a new workshop for the shots home, inside, end. Not written yet. `studio.py` (old workshop, part of J5) stays as it is.
- **Blocked by:** only the queue for the graphics card.
- **Go on:** `<bpy python> air_shots.py out/air "people;8.6,2.3,1.05;2.0,-3.0,1.3;32;4" 0,1 1920x1080 192 <world>.blend`

## What the next owner must know
- **Order of calls, town:** `town.build(coll)`, `town.walls(coll)`, `sky.build(coll)`, then `town_quarter.build(coll)`: it removes house_ne2 and rebuilds house_se0 with the portal of the passage. `build_scene.py` does all this. Fronts are measured from photographed panoramas (`facades.py`, results in `fronts/`, in the repository).
- **Rule:** nobody changes a file that `build_scene.py` reads after J5 is pinned. Every film frame stores a checksum of its world and of `air.py`.
- **Exposure:** lane and passage lie in shade: lane +1.6 EV, passage +1.2 EV, constant within a shot. The backs of the library towards the park (x = 30) were taken out after the user rejected them: no shot may look from the park at the houses.
- **air.py in a render:** `air.add(scene, camera, off=objects)` once per shot, `air.pose(scene, t)` before every frame, `air.mist(scene, camera, path, seed=k)` after the picture, `air.apply(rgb, path, gain)` when grading (needs numpy, cv2, OpenEXR, no Blender). `rooms(camera)` decides where mist is worth its time; the square only when the view goes towards the sun.
- **Why the mist is not in the picture itself:** it cost about 40 s more per frame. Its noise is taken out by a filter guided by the finished picture (`air.smooth`). Flicker over 12 frames with a still camera: 90 % of the pixels change by less than 1.2 of 255, the grain of the film is 2.1. Not measured with a moving camera.
- **No shaft of light in the passage** is geometry, not a fault: the beam is in the mist picture, but from the film's side it lies only in front of the sunlit wall, which is about 50 times brighter.
- **Workshop, decided:** own file and own .blend (collection `studio` filled, `campus` empty), because J5 must not change. Same place, floor height and shapes within the robot's reach as in `studio.py`; nothing within 1.5 m of the robot's path; no brands; CC0 only; at most 20 s per frame on a T4 at 64 samples. Wanted: shelves and bench full of sorted things and real robot parts from `mk3/out/robot.glb`, key light from one side (open roller door), dim lamps behind, floor with dust, tyre marks and a drop of oil instead of white specks. Check with `check_selfcut.py` and `check_holes.py`.
