# Staircase take on the campus

This is a simulation-only bench. It requires the complete surveyed seven-step campus, an empty robot and a clear flight. Never use these commands to drive hardware. The test only covers this layout. A successful individual climb cannot establish a population success rate.

See [the two mass tables and contact refinement study](INERTIAS.md) for the film edition, its exact 35B driver and the independent CAD inertia replay.

## Reproduce

From the repository root use the project environment with MuJoCo 4.2.0, NumPy 2.5.3 and Numba 0.68.1. Use new work and take directories. The two processes in the audit run sequentially.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
p=mk3/bench/stair_take
python "$p/test_take.py" -v
python -u "$p/prepare.py" work 33001 --support
python -u "$p/capture.py" work 33001 take
python -u "$p/audit.py" work take
"$BPY" "$p/mesh.py" "$CAMPUS" take mesh.json
```

Set `BPY` to Python with Blender 5 and `CAMPUS` to the packed scene pinned in the film. The last step checks geometry without rendering, changing or saving that file.

To replace the controller pair use the following preparation instead. The snapshot keeps the 14 estimator entries at indices 96 through 109. The requested size includes these. Both wrappers are rebuilt. The basis functions, friction test, delays, tables and actuator limits stay in force.

```sh
python -u "$p/prepare.py" work 33001 --ctl candidate/ctl.py --ctlb candidate/ctlb.py --mem 114
```

Pass several seeds to amortize initial compilation. To draw additional seeds with exactly the same sources use `python "$p/prepare.py" work 33002 --existing`. Results are written to separate `screen-SEED.json` files. Capturing a seed requires a completed seven-step screen with no `cl.judge` violation. Keep rejected cases. A score for the population must come from an independent campaign under that campaign's declared selection rule.

## Geometry and physics

The world origin of local stair coordinates is (6.58, −1.30, 0.12) m. Positive x follows the flight, y points left and z points up. There is no rotation or change of scale. Riser i, numbered from one, lies at local x = 1 + 0.32(i − 1) m. Its upper surface is z = 0.9i/7 m. The rounded corner has a 9 mm radius. The final landing lies at world z = 1.02 m. Use the constants in `demo/world/layout.py`. The historical introductory diagram still describes a previous staircase.

The screen uses an isolated copy of the `--support` bench with the active model, specification and collision shapes. It keeps both the source guard and the impact counters. `Robot.__init__` already raises the mast before the bench copies the mechanical data. The isolated `roll.py` removes the historical second lift and its extra inertia in both setup and validation. The change leaves the mast collision geometry active. Each screen checks the empty base moments and centre of mass against the initialized robot. It also checks that all three rows compiled from the climb and retreat tables equal `StairClimber.parameters()`.

The screen uses the exact nominal rise 0.9/7 m and no stair jitter or payload. It draws initial placement, friction, sensor bias and noise, map errors and command lag from the seed. The campus run starts afresh on the actual paving with `campus.robot`, uses the full set of fixed and movable solids and integrates at 500 Hz. Its placement, friction and observation error parameters come from the same draw. The two trajectories can differ. The screen has a flat approach, ideal landing, sampled torque ceiling and its own compiled sensor implementation. The campus uses the actual pavement and landing, the active motor limit at the measured shaft speed and the `StairClimber` interface.

The simulation supplies a noisy local pose, forward and vertical velocity errors, angle biases, rate bias and proprioception. As in the original protocol, the initial two risers and subsequent views are simulated map readings using the measured error distribution. There is no camera image processing or autonomous survey of an unknown staircase here. Only the measurement packet and requested views reach the controller. Neither the recorded terrain forces nor a later sample is a control input.

The take probes each riser, tread and rounded edge at two lateral positions in the MuJoCo model. Since the square bed is flush with the last riser up to 12 mm below the top, the face probe runs 10.5 mm below the top, between the bed and the rounded lip. The XML rounds lengths to 10 µm. The ground contact on a manifold is the midpoint minus half the signed separation along the normal pointing into the robot. The contact audit checks this point against the collision primitive and the Blender audit measures its distance to the evaluated granite mesh. Surface wear, joints, varying stone placement and a slight radius increase in the artwork make the latter distances nonzero. Even small distances do not establish CAD clearance or model tyre deformation. Keep the integrated film collision and joint tests.

## Files and timing

* `manifest.json` identifies the pilot, tables, plant, world and mission judge. Keep the five pilot files together in the driver folder for the film's independent driver check. The captured file records both its historical MD5 interface and SHA-256 bindings.
* `stairs.json` is the unmodified Recorder output at 60 Hz with the accepted loads for every solver interval. The mission load judge is compiled from its two definitions in `autonomy/play.py`. Both this judge and the independent film thresholds apply.
* `raw.npz` stores the pre-step generalized positions and velocities, packets with channel labels, requested views, four commanded, delayed and applied torques, controller memory, estimates, post-step energy and edge loads. The final generalized state is separate. The first state corresponds to time zero. Command k advances the plant from kΔt to (k+1)Δt. An accepted physics interval with substeps requires an extended raw schema, so this bench rejects it.
* Each contact row contains the interval index, robot and terrain geom indices into `names`, signed separation, midpoint xyz, unit normal toward the robot, force xyz on the robot, compressive normal force and friction. Coordinates are in metres, force in newtons and time in seconds.
* `supports.csv` records both wheels and each tip roller separately at full rate. `audit.json` measures gaps using positive summed normal load. Dual support denotes crossing without retreat while both arm states request support. The whole-crossing measure also includes deliberate release. These measurements do not certify every transition safe.
* `audit.py` reconstructs each controller call from its packets alone. It independently repeats the full dynamics in a fresh process and checks both archive digests. The ten-second trial window is for verifying measured height and step size only. Existing film, CAD freeze, score, controller release, collision, wind, sight lines and timing requirements still apply.

## Control take, seed 33001

The unloaded support controller completed the campus route on its first attempt with grip 0.74498 and a three-interval command delay. The friction test ran for 2.284 s, the first crossing began at 7.740 s, and the final crossing ran from 26.428 to 27.212 s. The recording ends at 33.562 s. The last ten-second check window ends 0.896 m above the initial axle height. Do not describe the 10 s excerpt as the time to climb all seven steps.

All 16,781 command vectors reproduced exactly and none clipped. The controller requested one fresh view in each of the first six notches. It requested 443 more in the final notch. The original `ctl.look` immediately returns for i ≥ n, so these requests do not provide additional edge measurements. The original request history and corresponding random draws are preserved.

Both complete simulation runs produced identical `stairs.json` and `raw.npz` files. Peak motor torques were 58.56, 58.56, 109.32 and 75.08 N·m in wheel-left, wheel-right, front and rear order. The model consumed 2,232 J at the drives. Recorder measured peaks of 203 and 300 N in the two arm planes at 15 Hz, 480.4 N at the tyre edges at 100 Hz and no overload episodes. The pilot did briefly lose contact at the front. During a command requesting both arms, the longest such gaps were 36 ms on the first step and 28 ms on the last. The last crossing included 390 ms without front load when deliberate release is counted. No crossing had an interval without any loaded support. Keep this pilot as a control for the next controller.

The measurements below are independent of the animation. Mesh distances run from the terrain-side contact point to the nearest point of the corresponding evaluated object, including the bevels and gaps in the paving. A 5 mm discrepancy is an additional survey warning, separate from the tighter film limits for material penetration.

| Surface | Contact points above zero load | Largest mesh distance |
| --- | ---: | ---: |
| Pavement slabs | 38,017 | 4.745 mm |
| Granite steps | 86,838 | 2.588 mm |
| Landing slabs | 24,948 | 2.001 mm |

The historical double mast translation shifted the centre of mass of the empty simulation up by 1.720 mm, from −19.178 to −17.458 mm with the arms stowed. It also added 0.037944 kg·m² to each of the first two principal moments. Those axes differ from the body axes. On the four unloaded, isolated, nominal flights below, both versions passed the compiled checks. These paired tests measure sensitivity to setup, not a population success rate.

| Seed | Historical time, s | Corrected time, s | Historical edge, N | Corrected edge, N |
| --- | ---: | ---: | ---: | ---: |
| 33000 | 36.644 | 33.792 | 357.6 | 363.5 |
| 33001 | 31.066 | 31.790 | 419.2 | 430.8 |
| 33002 | 36.298 | 34.078 | 357.0 | 367.7 |
| 33003 | 34.856 | 33.020 | 371.9 | 385.9 |
