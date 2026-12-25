# Campus recordings and guide trials

These are development simulations. Nothing has been built or measured on real parts. A recording alone does not establish that the hardware is safe or that every shot passes film verification.

## Configurations

[The driver](../autonomy/campus_take.py) starts each run at zero in full MuJoCo physics. It never imports a prior trajectory. The two configurations share the [alternative café traffic](actor_clearance.md). The robot has a map that omits movable furniture. Its simulated localization includes a noisy map pose. This is not a test of loop closure or real camera recognition.

| Mission | Robot | Scene | Cutoff |
| --- | --- | --- | --- |
| daily_round | [Skate speed](../autonomy/local_planner.py) at 0.25 m/s in local proposals, [drop inspection](inspect_drop.md) | 20 original stops and staged events | 1,700 s |
| follow_me | [Confirmed association](follow_confirmation.md), continuous order, split-return guard, steer target 0.40 m/s | [Cooperative guide](guide_clearance.md) and four stops | 230 s |

The inspection step requests a new viewpoint. Terrain measurements alone can clear a suspected drop. It neither erases walls nor gives permission to drive on an unverified surface. The two new switches on [Play](../autonomy/play.py) default to off.

* `--guard-split` filters candidate associations before the linear assignment. Two nearby LiDAR centres must lie within 45 cm of each other and the same fresh pedestrian prediction. At least one centre must be within 35 cm of this prediction. Every other prediction must be at least 45 cm from both. A pedestrian that missed one or more scans loses these two candidates only if each distance exceeds 45 cm and exceeds the fresh prediction's distance by more than 35 cm. Its ordinary predicted track remains available to avoidance. Two real people walking together can still be confused.
* `--landing-slide 0.4` shapes differential wheel torque in [WBC](../control/wbc.py) during normal front support when hover control is active. The front skate resists sideways motion. The first-order target is |vy + x ω| ≤ 0.40 m/s with a 40 ms response and x the instantaneous forward reach. The yaw-rate interval always includes zero so lateral drift alone does not request reversing the turn. Emergency braking, climbing and a lifted front arm bypass the rule. The original force, slip and actuator limits apply afterwards. This bounds a request. Actual slip may exceed the target. [Sim.est_state](../autonomy/simworld.py) estimates position and heading, while the other low-level states, including lateral velocity and yaw rate, come directly from simulation. Real sensor errors need independent work.

## Building the development archive

From a repository with both commits, use Python 3.13 and the versions in [requirements.txt](../requirements.txt). The numerical runtime needs MuJoCo, NumPy, SciPy and Numba. Supplying `--checkpoints` also includes the pinned cloudpickle and its licence. The bundle contains the exact source files, including the world recorder with contact onsets. The builder reads Git objects and leaves both checkouts untouched.

```sh
python mk3/autonomy/tools/campus_bundle.py campus.zip \
    --nav ec74ac6 --world 29ed3ab --checkpoints \
    --table /path/to/cad/mass_properties.json \
    --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
python -m zipfile -e campus.zip run
cd run
sha256sum SHA256SUMS
sha256sum --quiet -c SHA256SUMS
```

The example binds the 35.58042476766516 kg CAD export of 5f3bf4d. The pilot checks the trusted file hash, all seven body entries including centres and inertia tensors against the simulator's fixed table, and their mass sum. These checks do not prove the CAD export or the mechanical design. A new CAD requires its own trusted export, hash and simulator revision with the matching table. Check the dimensions, contact shapes, actuator model and controller against that revision before use. Never apply a certificate from the previous robot. The index hash for the example build is `5a542cca1dfcacca3db7a5db6686c3856ec1764fb84bae1f613f08745810caeb`.

## Development runs

In the extracted directory, give each run a fresh destination. The interpreter defaults to `python`. Set `PYTHON` to an absolute executable if needed. The wrapper verifies the contents, uses one thread, and asks OpenBLAS for Haswell. Different CPUs can diverge even with these settings.

```sh
bash run.sh follow_me --seed 0 --record --scans --keep --output follow_me-0 >guide.log 2>&1
bash run.sh daily_round --seed 0 --record --keep \
    --scan-step 8 --scan-step 9 --scan-step 10 --output daily_round-0 >daily.log 2>&1
```

The optional sensor windows are one-based mission steps for retaining the points and grid layers. Verify that every frame of the proposed sensor shot has current scans. For unrestricted sensor windows use `--scans` instead. A long round can need several gigabytes both when saving and when reloading. The display always retains available paths. None of these choices changes the sampling of forces. Omitting `--record` keeps the same loads with diagnostic pose sampling at 1 Hz and writes no take.

The process returns 1 for a flagged screen, including an incomplete time window. A crash or missing metrics must also count as unresolved. Read `start.json`, `metrics.json`, the progress log and, for recorded runs, `follow_me.json` or `daily_round.json`. Checkpoints save the running robot, planner and actors every 20 s for the guide or every 100 s for the round. They intentionally omit the live recorder. Use only trusted checkpoints for diagnostics. A resumed window cannot qualify a continuous take.

## Interpreting the evidence

The score keeps the original mission, fall and load criteria plus the actual recorder veto. All accepted refined contacts feed the 15 and 100 Hz load filters. The separate proximity observer samples the five planar navigation discs after each nominal 2 ms integration and at the initial pose. Its chord estimate assumes linearly interpolated actor and axle positions and unwrapped yaw. It is not a proof of clearance for articulated meshes or between samples.

At each 10 Hz scan, a fresh observation must have a current measured identifier. The evaluator maps its relative position using simulated pose, then asks whether exactly one pedestrian lies within 50 cm. Zero or several gives an ambiguity. A sole different pedestrian gives a wrong association. This test never drives the robot. The official right fraction uses a different 70 cm threshold and timing. Read wrong and ambiguous counts, number of fresh scans, longest gap including startup, and age at every arrival along with the official score. A guide that waits at corners is a different task from following an arbitrary walker.

An earlier guide trial had five combined inner-wheel excursions over the repeated limit. In local diagnostic replays from the same saved state at 140 s, the 140–141.5 s peak ratio decreased from 1.191 to 0.871 with the steering rule. On a separate 120–131 s restart the split guard yielded 110 fresh observations and no errors above 50 cm. The original remote run had three errors and only 70 fresh observations in that interval. Numerical divergence from the original began before the assignment under study. Both replays inherited earlier failures.

On the first integrated development archive (06884d6 with the 29ed3ab model and recorder), a 20.2 s prefix of seed 0 ran on AMD EPYC 9V74, Python 3.13.5. It contained 1,213 recorded frames, 10,100 integration samples, 167 fresh observations in 202 scans, no ambiguous or incorrect confirmations, no contacts and no load error. The smallest sampled disc gap was 0.12152 m at 13.422 s beside person4. The mission was incomplete. A reload at 20 s produced the same rounded distance, mission load summary and identity counters at 20.2 s. A second run from zero kept the load counters at the full integration rate and discarded the diagnostic 1 Hz poses. The forces, wheel pressure, contacts, scrapes, identity, minimum gaps and events matched exactly, as did every score field except the timing fields `ms` and `wall`. This comparison is confined to this prefix and machine.

The extractor was exercised with two windows, 10–16 s and 12–15 s. Both retained the failed completion status and the original loads. The stage reader found nine people instead of converting the car, barrier or ball into a pedestrian. The development result supplies no proof on new seeds.

## Extracting candidates

On the recording host use [campus_extract.py](../autonomy/tools/campus_extract.py). Supply actual measured times on the parent clock and an unused directory. This example tests a six-second diagnostic excerpt only.

```sh
python mk3/autonomy/tools/campus_extract.py follow_me-0/follow_me.json \
    follow_me-0/metrics.json clips --cut follow_me 10 16
```

Repeat `--cut NAME START END` to read the parent only once. The endpoint is exclusive. The tool carries through the original load events, checks the wheel series and records the parent hashes. It reports source failures even if a shorter excerpt looks clear. The first integrated guide archive did not label the three nonhuman actors by type. The extractor recovers these labels only when the exact expected actor order is present. It never changes poses. A legacy daily recording lacking the manifest remains diagnostic. Use [film checks](film.md) separately, including exact controller and mass matching, geometry, contact depths, human animation, camera and every-frame checks. A modified WBC file cannot use an old controller release.

## Reserved trials

The recognition handoff reserved guide seeds 10 through 17. Keep these out of development. After freezing the method, commit list, environment, CAD, model and expected panel, run each once in a new process. No seed selection by result. Keep the 7000 benchmark series unused. The guide panel applies to the cooperative scenario only. For a separate round panel choose its unseen seeds in advance and record them in the protocol.

```sh
bash mk3/autonomy/tools/campus_panel.sh "$FROZEN_MANIFEST_SHA256" results follow_me 10 11 12 13 14 15 16 17
python mk3/autonomy/tools/campus_report.py results follow_me \
    --manifest-sha256 "$FROZEN_MANIFEST_SHA256" --seeds 10 11 12 13 14 15 16 17
```

For separate workers partition the list before starting, then collect each mission-seed directory under one results folder and run the complete report. The runner writes individual logs, exit codes and a summary. Missing, invalid and mismatched records remain in the denominator. The report checks mission completion, contact history, forces, both identity scores on follow trials and sample coverage. Any wrong interval under the official score or any ambiguous, stale or wrong confirmation under the geometric score flags the trial. This is a conservative screening count, separate from the official score. Neither count is a release for filming.
