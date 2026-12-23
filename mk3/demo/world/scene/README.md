# The town of the film as one Blender file (J8)

The finished scene, so that nobody has to build it: square, streets, library lobby, river front, plants, clutter. No people and no robot are in it, the film adds both. The workshop is another file.

1. Download only this folder (0.6 GB):
   ```
   git clone --depth 1 --filter=blob:none --sparse https://github.com/gontary101/spherical-robot.git
   cd spherical-robot
   git sparse-checkout set mk3/demo/world/scene
   cd mk3/demo/world/scene
   ```
2. `python3 join.py` (Windows: `py join.py`) puts the parts together to `town_j8.blend` (0.6 GB packed, 2.0 GB open, 3.8 GB while it works; about a minute) and checks that nothing is missing. The files `town_j7…` hold the town before its last corrections, `town_j8…` what changed since; both are needed.
3. Open it with **Blender 5.0.1** (made with that version, not tried with another). Scene "Scene", start with the camera `cam_street`; eleven more: `cam_square`, `cam_stairs`, `cam_kerb`, `cam_cafe`, `cam_lobby`, `cam_door`, `cam_low`, `cam_along`, `cam_back`, `cam_patch`, `cam_top`. All pictures are inside.

It needs about 8 GB of free memory and a graphics card with 8 GB (5.6 to 5.7 GB measured at 1920x1080); 67 to 93 s a picture on an Nvidia T4 with 192 samples.

One picture as the film makes it, in `mk3/demo/world`, with a Python that has `bpy` 5.0.1: `python shots.py out/t street 1920x1080 192 <path>/town_j8.blend`, then `tools/grade.py` for the look of the film.

**Built for the cameras of the film:** there is no ground behind the houses, in the back yards, in the bed of the brook in the park and beyond the ends of the street (at the north end one can see it from the pavement). Checked on exactly this file: nothing stands in anything else (3,293 pairs), nothing hangs in the air, 99,572 pieces rest on something, and everything the robot can reach has a shape in the physics.

**Physics:** the shapes are those of J7, unchanged; recordings made with J7 fit this file. J7 itself, if somebody needs it: the six files `town_j7.blend.xz.*` one behind the other are an xz file.

**Build it yourself** instead: see `mk3/handoff/world.md` (about 1.8 GB of scans are fetched, then some 10 minutes).

**Licences:** all scans CC0 1.0 (list: `../ASSETS.md`), fonts Poppins and Reenie Beanie SIL Open Font License 1.1, all other shapes are made by the scripts of this repository. No real brands, no real people.

SHA-1 of `town_j8.blend`: `5b304bad76e7aa3b4e5448131c4190e0e158dc34`
