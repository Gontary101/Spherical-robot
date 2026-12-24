# Workshop geometry and sight lines

The packed file for the guided assembly has SHA-1 `17a3b40097feb10819898ef13d55907b975cd39b` and SHA-256 `4c004fe2ef19aafc8dcbdc8b97fbdd0754967aa6bcc7c72fd387d34089ea4711`. The previous studio remains identifiable in `scenes.json`. This entry covers the room. The robot still needs a frozen mesh, valid records and shot-specific clearance.

Rebuild and verify from `mk3/demo/world` with the workshop assets, the guided parts in `mk3/out` and Blender 5.0.1 as a Python module. For the SDK calls that start a child interpreter, also put the project Python on the search path.

```sh
export PYTHONHASHSEED=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python workshop.py out/guide9_new.blend
python check_workshop.py out/guide9_new.blend
python tools/pack.py out/guide9_new.blend out/guide9.blend
python check_workshop.py out/guide9.blend
python check_selfcut.py --studio out/guide9.blend
PLACES=$PWD/tools/workshop_views.jsonl python check_holes.py out/guide9.blend
```

A fresh pack may have a different file hash. Verify its geometry independently before choosing it. For the listed artifact the robot mesh used to construct the workshop has SHA-256 `a4467415e009dd582fcfd89079451c39b436850da741e1f99893b5dc9be7b6f2`.

Both room checks found 221 tested pairs among 102 objects with zero overlaps, and 99 supported objects with no gap above 1 mm. The nearest object to the robot centre was a stool 3.11 m away. The print and tape are now 0.20 mm apart. The minimum accepted inter-sheet distance is unchanged at 0.12 mm. All 44 candidate meshes passed, with no named exceptions. An empty selection now fails.

The open door previously exposed a gap between the paving and the horizon. The service yard is enclosed behind it. The saved views are 25 distinct sampled positions from the start, middle and end of all current studio shots with the unfolded recording, using the camera positions from `filmspec` rounded to 10 µm, deduplicated at 1 cm. The 954,374 test rays found zero holes. There were 25 isolated hits on moulding folds. The visible front-facing two-triangle floor covers [55.0,64.6] × [−5.0,5.0] m in world coordinates. The isolated-room check refuses to handle a loaded campus. Run the separate campus ground and ray checks for outdoor shots. Rebuild the view list if a studio camera changes.
