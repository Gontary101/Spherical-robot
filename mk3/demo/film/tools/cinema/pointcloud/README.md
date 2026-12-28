# Perception overlay in Blender 5.0.1

The `sense` shot displays 51 laser scans over 120 frames. Blender 5.0.1
cannot allocate the requested number of points through the collection API
used by the original overlay. The adapter converts a temporary vertex-only
mesh to a native PointCloud. It discards the temporary scene and mesh,
then fills the position and radius attributes. The cloud uses the original
material and collection. Its points have a radius of 5.5 mm.

Each row of `frames.json` gives the scan ID, point count and SHA-256 of
the ordered XYZ triplets as little-endian float32. Counting each displayed
frame yields 468,051 positions. The adapter reads the values back from
Blender and checks both coordinates and radii byte for byte. A consecutive
run using one scan requires one allocation. A restart reloads the first scan.

## Worker invocation

Run the entry point within the isolated child of the production worker.
Place these three files together in a fresh immediate subdirectory of the
worker. The child's working directory must be the worker itself. Keep
`produce.py`'s normal scene environment and staging, with the original
temporary `crowd.py` and adjacent `crowd` tree. Use absolute paths.

```sh
export FILM_OUT="$PWD/root/out"
"$BPY" -B -u "$PWD/pointcloud/entry.py" "$STAGE/crowd.py" sense \
  --root "$STAGE/crowd" --width 1920 --samples 80 --noise 0.036 \
  --minimum 16 --threads 5 --frames "$(seq -s, 0 119)"
```

For preflight, insert `--output preflight --test` before `--frames`.
On resume, use a sorted, comma-separated list of missing frame indices.
The adapter checks the crowd program, input files, module and frame table before
installing the storage method on the first import of `robot_shots`. Other
shots use their usual entry points.

Keep the worker's `sense53-events.jsonl` alongside the production receipts.
It records the installed program and adapter and the verified scans of
each attempt. Check coverage against all 120 frame indices before assembly.
Scan readback verifies data inside Blender. The image receipts and the
picture review verify the rendered result separately.
