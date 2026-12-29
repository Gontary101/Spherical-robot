# Optional J8 film town

The finished Blender scene includes the square, streets, library lobby, river front, plants and street furniture. The film adds people and the robot separately. The workshop uses its own file.

## Restore from Git

The eight compressed parts (about 550 MiB) are available in the history of `main`. Use Python 3.9+ and allow 5 GB of free space at the destination, plus space for Git objects. Run these commands from the repository root.

In a **shallow clone**, fetch the revision containing the scene. The command keeps your working files and branch unchanged. Skip it in a full clone.

```sh
git fetch --no-tags --depth=1 origin b0fda622e1036cd38986d16b2d5e9996e855aa8e
```

Assemble the scene outside the checkout.

```sh
python3 mk3/demo/world/scene/join.py --from-git ../gyra-scenes
```

The script reads the scene directory by its Git tree ID `c5219f87d68dd153cc90e0426fcc782d10e880a2`. A partial clone may fetch missing objects on demand. No tag or older checkout is needed.

## Restore from local parts

Keep `join.py` and `PARTS` together with the following files from the same scene revision.

- `town_j7.blend.xz.00` through `town_j7.blend.xz.05`
- `town_j8.new.xz.00`
- `town_j8.pieces.xz`

Run `python3 join.py` there, or `python3 join.py OUTPUT_DIRECTORY`. This mode needs only the Python standard library. On Windows use `py` in place of `python3`.

Both modes verify the size and SHA-256 against the [film edition](../../film/tools/cinema/edition.json) identity pinned in the script. The default destination is next to the script. Publication uses a hard link to avoid overwriting an existing file. Use `--force` only if you accept atomic replacement of the destination. The output is **town_j8.blend**, 1,994,348,635 bytes, SHA-256 `2a188341f5823a24af3dc64e481dbbc499abf8d4a077b2fa339a9583b76a8cfa`.

## Use the scene

Open with **Blender 5.0.1**. The scene named `Scene` includes `cam_street`, `cam_square`, `cam_stairs`, `cam_kerb`, `cam_cafe`, `cam_lobby`, `cam_door`, `cam_low`, `cam_along`, `cam_back`, `cam_patch` and `cam_top`. All images are packed. Allow about 8 GB of available RAM and 8 GB of graphics memory. Measurements at 1920×1080 with 192 samples on an Nvidia T4 were 5.6–5.7 GB of graphics memory and 67–93 seconds per picture.

For one frame, from `mk3/demo/world` with `bpy` 5.0.1, run `python shots.py out/t street 1920x1080 192 PATH_TO_SCENE`, then use `tools/grade.py` for the film look.

The set was built for the film cameras. Ground is missing behind houses, in back yards, in the park brook bed and beyond the street ends. The northern edge can be seen from the pavement. J8 retains J7's physics shapes, so J7 recordings fit this scene. The six J7 parts in order form a single XZ stream. See [world notes](../../../handoff/world.md) for the procedural build.

Scans are CC0 1.0, listed in [ASSETS.md](../ASSETS.md). Poppins and Reenie Beanie use the SIL Open Font License 1.1. The repository scripts create the remaining shapes.
