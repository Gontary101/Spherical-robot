# Mk3 navigation benchmark

Run from the repository root with the Python environment in
[requirements.txt](../requirements.txt). The sampler uses NumPy, SciPy and
the shared [terrain generator](../../sim/terrain.py). No policy checkpoint
or training environment is needed. The launcher places the verified b30959c
CAD inertias in a temporary snapshot for the controller and simulator.
Direct execution of `autonomy/bench.py` uses the film model by default and
cannot produce a current CAD score.

```sh
python mk3/current.py bench --only maze --kin --seed0 0 --episodes 1 --procs 1
python mk3/current.py bench --sets standard --seed0 7000 --episodes 32 --procs 1 --out mk3/out/nav_final.json
python mk3/current.py bench --report mk3/out/nav_final.json
```

The first command is a kinematic smoke check. The second runs 416 physics
episodes. The third writes `mk3/out/bench_nav.json`. Check its
`score_status` before using `score_nav.json`. Only `written` means the
score belongs to this report. A partial or nonstandard report warns on
stderr, lists `score_exclusions` and leaves any earlier score untouched.
Eligibility requires all 13 standard scenarios at seed offset 7000,
episodes 0–31, with normal map settings and no execution errors. The model
and settings must match the CAD defaults in `bench.py`, including final
camera, rules on, 35 mm kerb limit and `TREAD=best`.

Use the same launcher and settings when merging episodes. The run ID covers
source files, arm dynamics and geometry, tyre choice, camera and LiDAR
offsets (`CAM_OFF`, `MOUNT`), `GYRA_KERB_MM` and ramp rules (`--norules`).
Mismatched IDs or settings, kinematic runs and conflicting duplicate
episodes are rejected before either output is written. CPU and library
versions can still affect results. Counts are never scaled up from partial blocks. The original seed block is public and no longer
constitutes an unseen evaluation.

- `standard` selects 13 layouts and sensor conditions in [navcases.py](navcases.py).
- `slopes` selects 8° and 12° inclines.
- `new` selects kerbs, stairs, a 20° incline, rubble and a crowd of 12.
- `--only` accepts exact scenario names such as `"everything at once"`.

## Reproducibility

For the 17 rough-ground cases, the seed is 70000 plus the offset and
episode. Layout and initial sensor draws use seed + 991. Forces use seed + 5.
The sampler retains the historical draw order, including parameters
overridden by the fixed protocol. The 0.473 m sampling clearance governs
start-to-goal connectivity on the 10 cm grid. The controller applies its
own clearance rules. Kerbs, stairs and rubble keep separate generators.

The reference in `test_navcases.py` comes from the sampling routines at
`d8367a4` using the default sensor configuration. The pedestrian adapter now
returns actual positions while choosing targets, including the first tick.
The previous adapter could briefly return the origin. Initial yaw is used
directly without a quaternion round trip. The sampler ignores legacy sensor
environment overrides. Geometry checks do not establish identical trajectories
or validate historical performance. New reports omit the legacy paired
comparison and have their own source ID. Reproduce earlier reports using
their original source revisions and inputs.
