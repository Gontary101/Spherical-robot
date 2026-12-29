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
    --nav 3eb821f --world 29ed3ab --checkpoints \
    --table /path/to/cad/mass_properties.json \
    --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
python -m zipfile -e campus.zip run
cd run
sha256sum SHA256SUMS
sha256sum --quiet -c SHA256SUMS
```

The example binds the 35.58042476766516 kg CAD export of 5f3bf4d. The pilot checks the trusted file hash, all seven body entries including centres and inertia tensors against the simulator's fixed table, and their mass sum. These checks do not prove the CAD export or the mechanical design. A new CAD requires its own trusted export, hash and simulator revision with the matching table. Check the dimensions, contact shapes, actuator model and controller against that revision before use. Never apply a certificate from the previous robot. The index hash for the example build is `35e7e1bf2f3b68348112acc58e33127dc048cfaf7264e40de0534db86669de1b`.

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

## Cooperative guide in the lane

The optional `--guide-pass` on a fresh `campus_take.py follow_me` changes the staged guide. It also appears as a separate `guide passing` event in the scene log. Preserve the option in any panel, before the first seed in `campus_panel.sh` and as an option in `campus_report.py`. Do not mix the two scenarios.

* The guide's private map adds projected fixed collision shapes up to pedestrian height. For each cell within the projected bounds of a box, the additional separating axes are perpendicular to the box's projected edges. Round obstacles use enclosing rectangles. Terrain at a cell uses the height of the survey grid. Moving objects still use the initial survey. Separately check all actor and furniture positions on the measured trajectory.
* If another pedestrian stays within two person radii of an intermediate waypoint for a full second and the guide also comes that close, the guide can aim at the next waypoint. It must first check the original free route mask and the continuously swept disc against occupied cells. The pedestrian and robot avoidance code, walking speed, pacing, sight line and per-step checks still apply. The guided pedestrian always keeps the final destination. The log lists each skipped point and the time for which it was occupied. No scene waypoint or actor ID reaches navigation.

The `--limit .25` option in the legacy daily-round driver and `trial.nav.local.skate_speed=.25` in the packaged round constrain the planner's candidate twists. For linear speed v and yaw rate ω, in SI units, the limiting speed is

    hypot(max(0.046 |ω| − v, 0), 0.585 |ω|).

The front rollers can spin forward and cannot spin backward. The model bounds the reverse and lateral components at offsets enclosing the front rollers over arm travel. A scalar contraction of v and ω keeps curvature unchanged. Forward motion with zero turn rate is unaffected. Actual contact velocity and normal force can differ. A guide trial has no such candidate restriction unless it specifies `--guide-skate`, which uses 0.25 m/s. Both drivers keep the low-level 0.5 m/s command ceiling on unsurveyed ground. The measured speed can overshoot. No smooth-ground permission is available here.

## Reviewing the 60 Hz recording

Use the identical extracted run directory and its source archive. Keep the parent files alongside the results. The legacy archive lacks its own source manifest. Comparing all extracted source files with the original archive after the run is an additional check of the files present, and does not attest execution.

```sh
# In the run directory. TOOLS points to mk3/autonomy/tools in the review code.
export PYTHONPATH=$PWD/mk3/demo/film:$PWD/mk3/autonomy
python "$TOOLS/campus_round.py" daily_round.json metrics.json round --archive "$ZIP"
python "$TOOLS/campus_contacts.py" round/round_*.json --out round_contacts.json
python "$TOOLS/campus_focus.py" round --archive "$ZIP" --film "$FILM" --out round_screen.json
```

Set `FILM` to the film team's complete, pinned `mk3/demo/film` directory. Run each command even when a prior diagnostic returns 1 and leaves output for review. In the packaged version the mission names its output subdirectory. For the guide use `campus_round.py guide/follow_me.json guide/metrics.json clips --archive "$ZIP" --guide` and run the contacts tool on the full recording as memory allows. The guide clips show the final ten seconds of each completed or failed leg, preserving that status. The per-leg velocity percentiles are 0, 5, 50, 95 and 100. The axle-to-guide percentiles are 0, 50 and 100. Motion is counted at |v| ≥ 0.05 m/s.

`campus_round.py` anchors each campus camera to a mission leg using the cue in the film plan or a nearby measured coordinate. It keeps whole 100 ms periods and marks the inspected 50 Hz actor clocks. The sensor view keeps the point cloud and elevation grid. Other views keep paths, speech and original actor samples while omitting the heavy scans. Every cut inherits the parent forces including failed verdicts. The archive includes mission metrics and source, recording and excerpt digests. Both a complete round with a missing camera and an incomplete round remain flagged.

`campus_contacts.py` rebuilds the simulator's actual collision geometry, including the moving mast and furniture, on the raw 60 Hz camera samples. It checks actor pairs, all actors against the robot, and both against fixed objects and recorded furniture. It excludes the ground and objects explicitly parked at the simulator's offstage height. A broad-phase test discards pairs whose axis-aligned enclosures are separated by more than 30 cm. Signed MuJoCo distances below 30 cm are reported by category, with any penetration reported per pair. Actor coordinates are quantized to 1 mm, so allow for rounding when interpreting very small distances. This screen does not cover inter-frame motion or mesh-to-mesh interference. Retain the accepted physics-step contact history and film verification.

`campus_focus.py` checks the archive and each excerpt digest, the mass and controller files under the release selected by the film, the published tyre law, recorded forces, robot and actor motion, shot coverage and timing, scene fingerprint, old-wall prohibitions, caption claims, speeds and camera projection. It also runs the normal film eligibility check with the CAD freeze requirement intact. A robot projecting inside the frame may still be occluded. Blender verification, all frame checks and a decision on the whole parent are separate.

## Development evidence on 35.580 kg

The measured-policy seed 0 attempt failed the last of four guide stops at 203.5 s after a 25.1 s measurement gap. The confirmed-policy attempt (archive `737fa065925b1f85bb77d9136360545c2bf9e6258c29975e2398999a9cccc872`) kept 2,090 fresh observations in 2,125 scans, with no incorrect or ambiguous fresh confirmations. It reached three stops. The fourth failed for lack of progress at 212.5 s. The nearest projected pedestrian gap at nominal substeps was 0.21790 m and the peak front lateral 15 Hz force was 74.90 N. There were no logged robot touches. At 29.184 s a 60 Hz post-run check found a separate 4.36 mm geometric overlap of the guide cylinder and the wall cap `rampwall3_t`. The top extends 15 mm beyond the wall. Testing only whether each cell centre lies inside a projection missed that corner.

At 140 s the guide and lane0 were 0.690 m apart. Both repeatedly turned away from each other as they tried to occupy the same space. For a diagnostic seven-second restart the guide's initial route was reconstructed using the recorded departure track and all 18 waypoints checked against the saved path. Enabling only the intermediate waypoint rule moved the robot from (7.752, 24.447) to (8.731, 24.698) m. It kept the guide on all 70 scans. The minimum projected pedestrian gap in this window was 0.94453 m and no force counter crossed a repeated limit. The earlier overlap and the original failed run stand. The subsequent full-height private map has a separate nominal route check with furniture fixed. With samples every 20 mm or closer, the least sampled signed distance among the four nominal legs was 0.111 m. A fresh complete run and its own camera checks are still required.

## Development round variants

The two switches below are independent. Pass them to `run.sh daily_round` before the output folder. Include the same switches before the seeds when using the panel launcher and when auditing it. The panel checks the initial and final scenario logs. Keep the two missions and alternate traffic settings separate.

* `--slide-round` sets the same experimental 0.40 m/s roller landing target used on the guide. The local planner's 0.25 m/s candidate restriction remains active. All contact, torque, wheel and recording limits are unchanged.
* `--yield-ball` lets pedestrian actors react to the measured ground position of the free football. At the 50 Hz actor update a ball centre within 0.25 m of ground height triggers a disc check. Free walkers consider a tangent when moving toward the disc within 0.7 seconds of the desired clearance at their walking speed. Its radius is the sum of the actor and ball radii plus 0.10 m. They hold when both directions are obstructed. Walkers confined to a café route can halt on that route. The event log counts steering and holding steps. The rule does not predict the flight, move the football, move a destination or supply a measurement to autonomy. Check for overlaps even with this option.

In the integrated seed 0 development run a front inner roller hit the edge of `pavement_n` while reversing during a yield. At 323.990 s its contact point was (5.564, 5.742, 0.120) m. The 100 Hz inner-arm ratio reached 1.212. The 15 Hz front side load reached 92.05 N against an 80 N limit. An independent 320–324.2 s restart from the saved state reproduced this peak. Separate diagnostic restarts at 320 s with the steering target active through 340 s gave the following results. Each restarted recording begins a new force history.

| Steering target | Peak 100 Hz arm ratio | Peak 15 Hz front side | Least sampled projected pedestrian gap |
| --- | ---: | ---: | ---: |
| 0.40 m/s | 0.641 | 45.48 N | 149 mm |
| 0.19 m/s | 0.890 | 45.51 N | 115 mm |

The 0.40 m/s variant was selected for development. Controllers diverge before the seam. This is a comparison over a short manoeuvre with different trajectories and machines. The failed parent run remains failed. Even a restart using the original controller at 300 s on another CPU diverged before the impact.

On the legacy round the simulator recorded a 221 mm overlap of person1 with the grounded football beginning at 384.6 s. Separately, the mission prescribes a 0.43 kg football launched at 5 m/s toward the moving robot. It struck capL at 432.54 s. Keep the impact in the official touch count and in the stricter screening result. Neither an official mission pass nor a reaction by the staged pedestrian suffices to claim contact-free travel.

## Pedestrian and corner trials

Development build `3eb821f` with world `29ed3ab` and the table above produced SHA-256 `66c3d7255feccea0aadad0acba9401cb4e2781980fcf2747ebd27ee1cc14c2eb` for the archive including checkpoint support. The following two commands exercise the optional rules. Keep the options in the panel manifest and in the independent report. Do not mix trajectories or results from the variants.

```sh
bash run.sh follow_me --seed 0 --guide-pass --guide-wait --lane-clearance --street-clearance \
    --record --keep --output guide
bash run.sh daily_round --seed 0 --yield-ball --slide-round --lane-clearance --street-clearance \
    --record --keep --scan-step 8 --scan-step 9 --scan-step 10 --output tour
```

* `--guide-wait` changes the cooperative guide's response to a blocked body-width line between walker and robot. At a blind corner the guide waits for the robot to come within the existing following band of 1.75 + 0.35 m. The guide still checks the next step against furniture and actors. If both are waiting and the robot stays within 10 cm of a fixed point for two seconds, the guide can move while the range is within the original 2.60 m. The robot still obtains the guide position from its own measurements.
* `--lane-clearance` checks the next 35 cm of the three market walkers' paths against projected furniture. A passing walker tries the sides with room for a pedestrian and maintains 62 cm of separation between centres when approaching another walker. The rule only tests the current positions of the others. They can still approach from another direction. The test does not replace checking the recorded poses.
* `--street-clearance` extends this survey to the free street walkers. An attempted step into an obstacle during a manoeuvre around the robot leads to a 300 ms pause before reconsidering the path. Elsewhere they can use a clear alternative direction. The café walkers remain on their dedicated routes. A stationary obstruction can cause a wait of indefinite duration.
* The ground ball rule now commits to the selected side. If the desired transverse motion reverses by more than five percent of nominal walking speed, the walker pauses for 300 ms. The previous rule could reverse at the 50 Hz actor rate. In a separate actor-only replay of 375–391 s of the 520 s rehearsal, the original trajectory of person1 was reconstructed to 0.48 mm mean position error. The revised rule reached the next waypoint with 300 mm minimum planar separation from the ball. Robot motion was held to the recorded path and cannot establish the result in closed loop.

The first occupied-corner run reached three stops by 130.4 s. The last correct observation before a loss was at 188.0 s. At 206.1 s the earlier controller assigned lane1 to the guide's old identifier. The run ended at 230 s with 105 incorrect and one ambiguous fresh association. The guide crossed a wall cap by 9.5 mm and lane1 crossed a stall by 338 mm. The independent full-height trial had no incorrect confirmations. It lost the guide at 175.7 s and failed at 200.9 s. Its recorded walkers intersected a cabinet and a stall.

For a separate diagnostic, a restart at 180 s of the first run used the full-height actor survey, market steering, shorter corner range and stricter association from `f5c28c6`. The fourth arrival was at 195.4 s. All four arrival ages in this composite trial were zero. There were 1,890 fresh confirmations in 1,955 scans without a recorded incorrect or ambiguous association. In the 15.5 s restart alone, 7,750 force samples had no exceedances. Across 931 frames and 5,161 narrow-phase checks, minimum sampled distances were 141 mm between actors, 254 mm between actor and robot, and 94 mm between actor and static scenery. Earlier penetrations remain in the original history. This restart cannot be used for a film or counted as a complete trial.

## Stand-off and pedestrian speed

During a development attempt the robot stopped at the café with the guide 2.108 m from its axle. Its own estimate had already met the 2.10 m criterion. At the 20 s checkpoint, the cooperative guide had accumulated over 14 s at a blind corner. The revised wait rule above resolved this stand-off in a diagnostic 20–36 s restart using `3eb821f`. The first stop was acknowledged at 33 s. There was no recorded incorrect, stale or ambiguous association. The restart alone included 8,000 accepted force samples and 13,068 narrow-phase checks on 961 camera frames without an exceedance or intersection. The market restart described above also reached the fourth stop at 195.4 s with this revision. Both restart trials used the lane survey. Neither restart activated the separate street rule.

For a separate actor-only sensitivity check, hold the robot on its recorded path interpolated to 50 Hz. From the 20 s café and 180 s market checkpoints vary walking speeds by −10%, −5%, +5%, +10%. Apply each change to the guide only, all other walkers only, and both together, including the aisle walkers' speed ceilings. Activate the optional street rule in these cases and a nominal comparison, alongside a replay of the exact actor options in the restart. Across the two unmodified replays the guide's largest deviation from its recorded position was under 0.7 mm. Across the 13 street-rule cases per location, at 32.9 s the guide was 0.560–0.566 m from the café target after one stationary restart. At 195.4 s it was 0.098 m from the market target with a minimum planar gap of 0.140 m or more from the other walkers. The simulation held the robot trajectory fixed and did not verify identity, loads, contacts or the robot's response to different timing.

`lane0` changed direction abruptly 6–10 times in the market passage. The short-term steering rule could alternate toward either side of an oncoming person every 20 ms. In build `deb1c4f` the optional lane and free street steering include a pause of 0.30 s before such a reversal. It increments the corresponding event's holds and reversals. The rule does not apply to the guide or the dedicated aisle routes. Repeating all 28 fixed-robot replays reduced the number of immediate reversals in those market windows from 124 to zero, with none in either set of café windows. The guide reached the same distances from its targets and retained the same minimum separations to millimetre precision. The same build command with that revision gives archive SHA-256 `ed3146af46f100ce49d621f7e670268306f27ffbdcaa8efcc0579ce3150c6550`.

### Inspecting the recorded actor cadence

```sh
python "$TOOLS/campus_cadence.py" round/round_*.json --out round_cadence.json
python "$TOOLS/campus_cadence.py" guide/follow_me.json --out guide_cadence.json
```

This standalone diagnostic takes the compact JSON recording or cuts aligned to complete 100 ms periods. It checks duplicated rows, then compares each pedestrian's measured displacement against the reported velocity every 20 ms with a 1.5 mm allowance for quantization. It reports velocity changes greater than 0.65 m/s and flags consecutive velocities with a dot product below −0.10 m²/s². Exit 1 requests review of any such reversal. The half-second count identifies repeated changes. The 4 m count indicates proximity to the robot and does not test camera visibility. These are development diagnostics of kinematic actors with sudden stops, separate from the mechanical limits of the robot. The seven 520 s rehearsal excerpts had no flagged reversals. In a failed follow trial, over its final ten seconds, the guide had 167 and lane0 had 166.

## Seven rehearsal windows

The 520 s development run completed the first 12 of 20 stops with 261,687 accepted force samples. The original source SHA-256 was `1cd7efbe57e3dfc490c9aeec7cad8383c8df8c0bf7defe6219d6c5b2574b6cb9`. Its source archive `bbaeabb1638b0aac4453715d00e35d5e8792b788fb15db4c14353c983bb1dafb` predates the package manifest. The body masses, tyre law, WBC and low-level controls matched the `c6_guided` reference in the film checkout. With film plan SHA-256 `e5d49a6c36aa1d0ac192d4034c0c6aca9ca64503080ce6b704e734bc4048131f`, the seven excerpt files contained 4,740 camera frames. There were no overlaps in 36,959 narrow-phase checks. No visible projection of the base fell outside the frame. The CAD freeze check failed for all seven. Keep the parent issues including the actor and ball overlap, required impact and incomplete mission. Any change to the camera or film plan requires repeating the checks.

| Shot | Original excerpt interval (s) | Selected interval (s) |
| --- | ---: | ---: |
| zebra | 212.7–227.7 | 215.683–223.683 |
| kerb_low | 235.0–245.4 | 238.450–242.450 |
| people | 258.5–270.7 | 259.700–266.700 |
| wide | 271.5–282.8 | 272.300–278.800 |
| sense | 346.8–355.8 | 347.400–352.400 |
| cafe | 477.4–489.4 | 480.417–486.417 |
| desk | 501.7–510.8 | 502.600–508.800 |

## A distinct controller for daily-round replay

In the comparison against the `c6_guided` reference, 13 of the original 14 model and controller files match byte for byte. `control/wbc.py` has the steering option described above, with SHA-256 `2836a198f6d04e96f8ad281fd1c4006c6ccecb8522f7bc7e854428f5d0408a9a`. The current packages also include `free_roll.py`. All 15 files are identical across the three development packages below. The reference wheel law is `918d68e24264` and the controller reports WBC `ccaf3d38cbd0`. Keep this reference separate from the earlier WBC `cb1498e0a0d8`. The optional builder switch `--control REVISION` selects all controller sources and their matching arm table together. Omitting it uses the navigation revision.

| Run | Navigation | Further options after `--yield-ball --slide-round` | Host |
| --- | --- | --- | --- |
| daily34B | 852756f | none | Intel |
| daily34C | 852756f | none | AMD |
| daily35C | f5c28c6 | `--lane-clearance` | AMD |
| daily36B | 3eb821f | `--lane-clearance --street-clearance` | Intel |

The world commit is 29ed3ab, seed 0, on the 35.580 kg model. The `daily_guided/proof/manifest.json` reference SHA-256 is `2007254fa52b96ab2c63b6088efa412309d44e7d7dcda9397f709138f08160aa`. It includes the three archive hashes and every bundled file digest, the recorded start metadata for each run, the simulator table and compiled mass properties, and the original scenario. These are development records. A successful replay alone does not establish a mechanical release.

The later development runs daily38B and daily38C use navigation revision `867c13b`, the same controller and world, and `--wait-throw` in addition to the daily36B options. The archive SHA-256 is `0b3102102d2428fecde261f98dff58a482c9abeb5f58530063b2fbe35ed4066c`. The two-host daily16 reference SHA-256 is `2a883f899bcc67f294b2322d283b3e0b0083fa89d08eda0d9ffdab37a0084bdd`.

Keep the same Python environment, host and options. For example, from the extracted daily38B archive, retain the original in `tour`, point `ZIP` at that archive, `REFERENCE` at the two-host daily16 manifest and `TOOLS` at a separate copy of the current review scripts. For older packages copy the current `mk3/autonomy/contact_log.py` alongside those scripts. The original source index must remain unchanged. The observer writes its measurements after the replay ends, even if the strict screen exits with a contact flag. Keep the exit status and logs for both runs.

```sh
sha256sum --quiet -c SHA256SUMS
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 OPENBLAS_CORETYPE=Haswell
export PYTHONPATH=$PWD/mk3/autonomy
python -u "$TOOLS/campus_impulse.py" daily_round --table mass_properties.json \
    --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b \
    --seed 0 --yield-ball --wait-throw --slide-round --lane-clearance --street-clearance \
    --record --keep --scan-step 8 --scan-step 9 --scan-step 10 --output replay
bash "$TOOLS/campus_daily_proof.sh" daily38B "$ZIP" "$REFERENCE" tour replay validation
```

The two reports share `replay/impact.json`, which is tied by SHA-256 to the replay recording, its timing file and the observer source. Each report checks the original onsets and fine poses against it. Only a complete, matching pair with no issues may reach the clip selector. `validation/proof` holds the review files. Retain the raw parent inputs on the producing host.

The check requires distinct file paths and inodes, different benchmark files and matching SHA-256 values for every canonical recording column. The canonical mission result omits only elapsed processing time and profiling data (`score.wall` and `score.ms`). Retain the unchanged raw hashes and both run logs. With `--proof`, the clip archive includes the byte-identical reference, original report, replay report, impact evidence and metrics. The extractor checks all five digests against the clip audit immediately before packaging. The recorded torque columns contain four applied torques at 60 Hz with 0.1 N m quantization. The recorder also retains the force summaries and contact onsets over accepted physics steps. Unrecorded internal 500 Hz commands cannot be compared. File evidence alone cannot prove how a process was started.

A scripted strike remains in the raw mission count, score and contact data. The separate film review requires the original and the replay to agree on a single `ball_hits` launch. A shot may miss. At most one corresponding `ball0_0` strike in the prescribed flight window is admissible. A miss requires the absence of both ball touches and ball onsets. Both cases require a measured launch. The first two 60 Hz sphere-centre samples strictly after the event give an estimate of initial velocity corrected for gravity. The lateral start range must be within 0.10 m of 4 m, inward speed within 0.15 m/s of 5 m/s and vertical speed within 0.15 m/s of 3.549 m/s. The reported translational energy includes forward lead. Each onset retains start and end times, peak normal force and normal impulse over its first 40 ms. On impact a separate incoming velocity and energy estimate uses the last two ball-centre samples before the first refined contact. The independent walker screen uses the recorded sphere centre and the eight vertical pedestrian cylinders at camera times. It excludes other props and inter-frame motion. No other contact, actor overlap, failed mission, load issue or scrape is excused by the launch. Without a verified replay the original strict parent verdict remains in force.

### Bookshop crossing and complete guide trial

The development build `deb1c4f` reached the café in 21.1 s. After the last fresh observation at 76.8 s the mission timed out at 101.9 s. The next automatic request at 102 s selected another pedestrian. There were 1,280 incorrect confirmations across the run, one of four arrivals and no recorded actor or robot intersections. Continuous following now ends on a failed leg. It must not issue a new acquisition on the next leg. A route planner can fail multiple legs at the same clock reading. The external report retains each such failed leg without assigning a mean speed or manufacturing a clip.

Two runs of the earlier build `3eb821f` stalled where the guide and person1 approached the same passage at the bookshop. On the Intel host the robot waited around (7.6, 4.5) m until failure at 213.3 s. There were no overlaps in 195,236 collision checks. On AMD the guide tracking history had 390 incorrect and five ambiguous fresh assignments, and person1 reversed velocity 207 times. The recorded loads failed.

The proposed pedestrian priority rule lets person1 wait in the western bay at the narrow approach. Its speed remains bounded by the same pedestrian specification. In short MuJoCo diagnostics from saved states on these two runs, the guide advanced past the aisle in both. The Intel restart at 120 s struck a seam at 130.604 s with 94.54 N of front lateral load. Repeating the restart with the same 0.25 m/s candidate restriction used in the daily round gave 44.53 N through 135 s, 7,500 force samples and no exceedance. The AMD restart from 100 s with pedestrian priority alone gave 50.87 N through 122 s and 11,000 samples. The two short windows had respectively 16,937 and 15,040 narrow-phase checks without overlap. The original force histories are not part of the restarts. These tests are separate from a complete trial.

The script `campus_guide.sh` selects this configuration for the development archive built with `--nav 3546d77 --world 29ed3ab --checkpoints` and the table above. Run the external script from an empty extraction. It verifies the archive and file index, launches a fresh seed 0 guide trial and runs four additional audits. A nonzero result requires review. Keep `evidence.zip`, the full recording, logs and panel folder even when a check fails. The archive digest is `74ef4aa301f9fbadb879bbc06e65bf554955ee6fefc8739049cf637065b83bf7`.

```sh
PYTHON=/path/to/python bash "$TOOLS/campus_guide.sh" "$ZIP" >progress.log 2>&1
```

The complete guide37C development run reached the café at 22.1 s and the bookshop at 199.8 s. The remaining two arrivals did not occur within the fixed 230 s window. Keep this failure despite the successful component checks. The official right-target fraction was 1.0, with 2,265 fresh confirmations after acquisition and no wrong or ambiguous assignments. The observed tracking age was zero at both arrivals. No acceleration permission for smooth surfaces was granted. The 115,000 force samples passed the limits, the minimum conservative pedestrian separation was 197 mm and 182,334 narrow-phase checks of the camera samples detected no overlap. The cadence screen found no reversals. The guide spent 146.90 s waiting at corners.

For the next development comparison use the same frozen archive, vehicle, identity rule, aisle priority and steering constraints. The external launcher can leave the guide's default 2.6 m corner rule active by omitting the additional wait at 2.1 m. The 2.6 m arrival criterion does not change.

```sh
PYTHON=/path/to/python bash "$TOOLS/campus_guide.sh" "$ZIP" --default-corners >progress.log 2>&1
```

On an isolated 160–175 s restart of guide37C the default corner rule reached the bookshop at 168.4 s. The guide waited for 4.28 s in that window. The 7,500 force samples, 10,912 camera collision checks and 150 tracking observations had no exceedances, overlaps or incorrect identifications. A second test used a 20 cm viewing corridor while retaining full clearance for walking. It waited 13.70 s and had not reached the bookshop by the end of the restart. This second variant remains a diagnostic. Checkpoint comparisons may diverge from an uninterrupted run and do not replace a complete mission.

### Diagnostic of a recorded throw

Use the original recording host and the matching package on the Python path. Extract at least half a second before the launch through five seconds afterwards. For example, for an event logged at 468.8 s use the following commands. Preserve a nonzero extraction verdict.

```sh
python "$TOOLS/campus_extract.py" tour/daily_round.json tour/metrics.json flight --cut throw 468.3 474.3
cp tour/metrics.json flight/
python "$TOOLS/campus_flight.py" flight --out flight-report.json
```

The report includes the measured 60 Hz sphere centre, all nearby solid geometry including walking surfaces, interval velocities, translational energy and the original robot contact onsets. Each change of at least 0.2 m/s after correcting for gravity calls attention to a possible rebound. The report excludes the discontinuity that places the ball in the air. It cannot verify an impact between frames, remove a failure or establish a valid shot on its own.

### Optional wait before a throw

The AMD development run launched at 472.6 s. At 472.8 s person3 crossed the active football, with the recorded maximum penetration reaching 259 mm. The ground rule alone cannot prevent an airborne collision. In the separate Intel trial the ball was launched at 468.8 s. The only touch through 500 s was against capR at 471.46 s. This 2.66 s interval falls outside the direct-flight screen and requires investigation.

The new staging option `--wait-throw` requires `--yield-ball`. It keeps the original zone, launch point relative to the moving robot, speed, direction and target. Before calling the throw function the event handler evaluates a quadratic distance bound in the horizontal plane. At flight time t each walker can be anywhere within its speed ceiling times (t + 0.02 s) of its current position. The extra 20 ms allows for one actor update. An overlap with the radius of the walker, ball and 10 cm margin delays the throw until the next event check. All such delays are logged. This change is restricted to the scenario. It does not expose any new measurement or control to the robot. It predicts the intended 0.8 s flight only. Bounces and other obstacles still require checks on the actual trial. The trial and independent report retain a failure if the scenario does not launch exactly once.

```sh
bash run.sh daily_round --seed 0 --yield-ball --wait-throw --slide-round --lane-clearance --street-clearance \
    --record --keep --scan-step 8 --scan-step 9 --scan-step 10 --output tour
```

At a nominal robot position of (10.52, 3.5) m on the ramp with the base 0.34 m above the surveyed surface, a heading of 13° places the sphere centre inside `terrace_wall3` by as much as 215 mm of sphere-to-wall penetration. Headings between 17° and 19° start clear but intercept the wall cap during the first 0.1 s. This geometric sweep uses nominal positions. It does not identify the actual release angles in an earlier run.

The current `--wait-throw` rule additionally checks the full intended arc of the sphere against the non-robot collision solids at their current poses. It uses a copy of the physics data and the same launch function as the actual event. The centre includes the 110.02 mm vertical offset of the sphere from the free joint. Distance checks are spaced no more than 4 ms apart and require a 20 mm margin plus the maximum travel to the nearest sample at the largest ideal speed. These predictions are specific to free flight with zero spin and uniform gravity. Object motion, simulation error and contact after 0.8 s still require separate review. The event lists any obstructing geometry, sample time and gap. A sweep on the development model tested x=10.52 m, y=3.4 and 3.5 m, body height as above, forward speed 0.45 m/s and every integer heading from −10° to 25°. All cases from 10° through 19° were withheld and the cases from −5° through 5° remained clear. The live geometry poses were unchanged.

The flight diagnostic also reads the recorded `fine.ball0` pose samples every 2 ms while the ball moves. It estimates the first complete post-release velocity, the largest speed on continuously sampled intervals and the incoming velocity over the last complete interval strictly before each recorded onset. A gap in these samples precludes that estimate. `dents.ball0` stores contact geometry when the recorder's dent threshold was exceeded. These values are independent of the robot's force and impulse records. In a separate stationary launch test near (10.52, 3.40) m, the moving ball measured 5.000 m/s inward, 3.510 m/s upward and 8.024 J of translational energy over the 2–4 ms interval after release. The negative control against a wall immediately exceeded 108 J over the corresponding interval and failed the launch screen.

### Two contact clocks

`Sim.advance` asks the original mission contact evaluator every five 2 ms steps. A brief touch entirely between consecutive checks can go uncounted. Retain the official `score.touches` and `score.score.touches` exactly as recorded. For new recordings, `contact_log.attach` additionally groups the recorder's accepted contact onsets by obstacle or actor using the simulator's own classes, including free bodies. It starts another encounter after more than one second out of contact with the same thing. It retains each part-specific interval, peak normal force and normal impulse over the first 40 ms. The count is `score.score.refined_touches`, the observed encounters are `score.refined_touches` and the covered interval is `score.contact_window_s`. Restarts cover only the restarted portion. A contact at either cadence triggers the strict screen. No controller, integration or sensing code uses this audit. Reports predating this addition keep their old fields and need a separate inspection of the original onsets.

For a full simulation without a movie, `Play.run` attaches a passive observer to the simulator's accepted contact steps. The same observer supplies missing onsets when using the older recorder. It collects forces before a possible rollback and commits only samples retained by the simulator. The recorder keeps its existing columns and the original 100 Hz score. A caller that owns the callbacks remains responsible for its own audit.

### Vector impulse check

For a scripted contact the 100 Hz score must agree with the presence of penetration at a 10 ms clock boundary. A positive refined count and zero official touches set `ball_hits.refined_only` only when the penetration fits entirely between two such boundaries. The script keeps the official zero. It checks all accepted onsets against the list of obstacle, loose-body and actor names compiled in the seed-zero daily scene. A second body or second activation fails the exception. Both a hit and a miss require the observer evidence and a matching full-run ledger.

`campus_impulse.py` observes accepted integrator substeps for 1.1 s after release. Candidate steps rolled back by the integrator are discarded with their forces. At contact, `campus_balance.py` checks the original 500 Hz pose samples from release to 10 ms after the last penetration against the replay's free-joint positions and orientations. It requires uninterrupted substeps, a clear flight up to the single contact interval, no other body in that interval or the following 10 ms, no applied or passive forces and the original ball's mass, centre and gravity. The window includes constraint forces in the positive margin. The onset integral from strictly penetrating steps is checked separately, including the first 40 ms restriction. The maximum depth and peak force must agree with the recording.

For each accepted step of duration h the observer transforms the constraint forces into world axes, retaining normal and tangential vectors separately. The independent velocity at the sphere centre is `u = v + R (w × r)`, with world-space origin velocity v, orientation R and body-space angular velocity w and centre offset r. The momentum difference `m (u1 − u0) − m g h` must match the sum of force impulses step by step and over the complete episode. A rebound inside the measurement window invalidates the isolated-impact calculation.

In the frozen simulator, `Waking.step` recentres the ball for integration when the maximum absolute angular component exceeds 1 rad/s. Otherwise the offset frame contributes a discrete integration error bounded in N s by

```
m |r| h ((|w0| + |w1|) |w1 − w0| + h |w1|³ / 2)
```

The terms bound the change in the centripetal acceleration and the remainder of the rotation exponential after the linear term. The centred step has no offset contribution. A floating-point allowance uses machine epsilon and the magnitudes of the terms before subtraction. The bound is independent of the measured residual. It checks numerical consistency within this simulator. It cannot certify real-world impulse fidelity.

A development restart at 460 s with the guarded throw at 469.3 s reproduced all 851 fine samples through 471 s from an earlier diagnostic restart. The 100 Hz score reported zero, while penetration lasted from 470.04125 to 470.04975 s against capL. The recorded peak was 823.939 N. The penetrating normal integral was 4.707614 N s and the integral including the contact margin was 4.744118 N s. Thirty-seven 250 µs steps gave normal impulse (−0.400226, 3.457272, 3.223906) N s, tangential impulse (0.025220, 0.051467, −0.051996) N s and gravity impulse (0, 0, −0.039019) N s. The vector residual norm was 8.704×10⁻⁶ N s against a calculated bound of 1.800×10⁻⁵ N s. This short restart does not qualify as a complete mission or film take.


### Complete legacy daily-round result

The legacy 35.580 kg controller completed all twenty steps in 1,302.3 s (recording SHA-256 `59f96b349e644e024b1a77617cbce18db9538697621ecc7975a0479961791373`). It is ineligible for a release. Of 652,887 accepted samples, the filtered transverse force at the front arm reached 708.442 N, above the 570 N limit. The earlier person1 crossing also had a maximum recorded overlap with the ball of 221 mm. The independent camera checks found 220.36 mm at 384.784 s and 24.58 mm at the stair wall at 382.134 s. The later scripted flight began at 431.8 s. Its capL penetration interval ran from 432.5355 through 432.54425 s, with 824.91 N peak normal force and 4.74118 N s recorded normal impulse. The retained official contact time was 432.54 s. There is no independent vector impulse trace for that legacy recording.

The excessive transverse force at 633.442 s occurred on the continuous park heightfield descending from the hill, before the culvert. Both front and rear tip contact histories were empty between 633.142 and 633.440 s. At 633.134 s the robot was reversing at 0.248 m/s. At 633.434 s it was reversing at 0.608 m/s with −9.96° pitch. The inner front roller's peak normal force on the park was 507.41 N, followed by 245.33 N on the outer roller. These contact peaks are distinct from the filtered arm load. A local replay from the original 600 s state reached the hill waypoint at the recorded 614.3 s but diverged on departure at 618.6 s. It followed a different route and could not reproduce the original peak.

### Rear support while reversing downhill

`--reverse-support` is a daily-round development option. The selected controller changes only the optional decision to lift the leading rear tip while reversing slowly. No threshold, motor limit, tyre law, score, scene or physics parameter changes. Previous controller packages retain their original identities.

At 633.140 s in the legacy run, the measured terrain fell 2.720 mm across the 80 mm comparison. The estimated local grade predicted a 14.854 mm fall. Subtracting these gave a 12.135 mm apparent step against a 12 mm threshold. The wheel-map edge estimate was only 2.394 mm. The rear arm retracted, the front arm hovered, and the sum of wheel torques fell from about 13.1 to 1.7 N m before changing sign. Forcing only the front arm down made the problem worse. Braking while reversing down this grade requires the reaction of the rear arm.

The additional check uses the same wheel-to-tip tangent as the drive controller, based on the IMU pitch, rear encoder and known radii. It is active only in reverse up to 0.30 m/s, before lifting or feeling an obstruction, with a descending tangent below the 27 degree roll limit and less than 7 mm of independent wheel-map evidence. When the measured height does not rise across 80 mm, compare the apparent step to the rise relative to that tangent. Retain the lower estimate. All positive rises, both short-span tests, individual wheel tests, lateral obstructions, contact reflexes and separate down-step and climbing decisions remain active. The event log counts reverse checks with weak wheel evidence and the samples on which the rule changed the lift decision. The guard has no access to the true ground.

A simpler rule that vetoed every apparent step without net rise missed 41 lifts in a development sweep of steep grades and a blind secondary map. That rule was discarded. Run the paired survey of the tangent rule with

```bash
python mk3/autonomy/tools/campus_descent.py --out descent.json
```

With controller SHA-256 `c61f61a990aaada4f098ebaec33cb244c615f962c5c821105c6e977e8ccfab2b` for `climb.py`, 4,896 paired profiles preserved all original decisions. The 3,240 rising-step cases included 1,270 original lifts. The rest were below threshold or missed by both detectors. Another 1,080 cases covered level or descending changes, and 576 cases covered steps down to a shallower surface. The survey uses grades from zero through 40%, changes down to −100 mm and up to 40 mm, apparent step widths through 80 mm, and both normal and blind secondary-map conditions. These synthetic checks do not prove every possible obstacle is detected.

For the diagnostic replay use the original daily3 archive (SHA-256 `bbaeabb1638b0aac4453715d00e35d5e8792b788fb15db4c14353c983bb1dafb`) and the trusted 630 s checkpoint (SHA-256 `5113dd4ab41590c7b3220a6dbb1f559b8590e727d152667843704c1f7215aab2`). The script uses two separate processes, keeps the original module for the reference and substitutes only the candidate `Footing.look` method for the second diagnostic. Never load a checkpoint from an untrusted source.

```bash
work=$(mktemp -d)
cp mk3/autonomy/tools/descent/{compare.py,run.sh} "$work/"
cp mk3/control/climb.py "$work/guard.py"
(cd "$work" && sha256sum compare.py run.sh guard.py > SHA256SUMS)
cd "$DAILY3_ROOT"
bash "$work/run.sh" "$CHECKPOINT" "$work/result" 636
```

On an AMD EPYC 9V74, both restarts covered 3,000 nominal 2 ms steps. The original 100 Hz transverse peak was 708.442 N, maximum speed magnitude 0.72124 m/s, with 95 steps requesting rear lift. With the tangent check, those values were 152.550 N, 0.25499 m/s and zero steps. Of 600 reverse looks, 25 had a different decision. The guarded restart had no force counter excursions. Both restarts retain the original pedestrian/ball conflict in the checkpoint. The filters restart at 630 s and no part of this comparison can qualify the full run or replace footage from it.

### Two independent observations of the throw

The development package `campus17.zip` uses source `e8dfe73`, simulation `29ed3ab` and the same 35.580 kg mass export. Archive SHA-256 is `e5aac99ab9bee3a17851ee93c003682b7bc1b47ae0a2da8c147c590972f26299`, file index SHA-256 is `04579f5fca915e3b3f791fb5cd59753b244b61b195d100e134e89a7b3ee5c37f`. The two start records, mission, dynamics and sources have reference SHA-256 `2fd737c15762c9732133efe78a3cdaeda4076a24024424ed534102e3a3fcdcbb`.

Run the observer in each fresh process, once with `OUT=tour` and again with `OUT=replay` on the same host. The process can exit nonzero after a detected contact. Preserve both scores and all files.

```bash
sha256sum --quiet -c SHA256SUMS
export PYTHONPATH=$PWD/mk3/autonomy OPENBLAS_CORETYPE=Haswell
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python -u mk3/autonomy/tools/campus_impulse.py daily_round --table mass_properties.json \
  --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b \
  --seed 0 --yield-ball --wait-throw --slide-round --reverse-support --lane-clearance \
  --street-clearance --record --keep --scan-step 8 --scan-step 9 --scan-step 10 --output "$OUT"
```

With the updated proof tools external to this package, run `bash "$TOOLS/campus_daily_proof.sh" daily39B "$ARCHIVE" "$REFERENCE" tour replay validation` on B and substitute `daily39C` on C. Both `impact.json` files must come from distinct inodes and link to distinct benchmark timing files. The full physical ledgers, integration states, force samples and observer identity must agree exactly after removing only the two per-run file references. The initial observation is retained as `original_impact.json` with its SHA-256 in both reports. The independent replay retains the earlier `impact.json` name and geometry checksum. A source change, missing file, or hash disagreement vetoes publication. All ordinary launch, momentum, contact, mission and load tests remain required.

A 0.2 s negative control produced identical 60 Hz recording bytes with and without the observer and two matching 100-sample ledgers. The checker rejected the incomplete mission and the missing throw. This check covers startup and proof handling only.

### Crossing and turn diagnostics for the guide

Two more complete development runs failed the fourth arrival. The 2.1 m corner setting on B reached the café, bookshop and lane at 22.0, 150.7 and 184.5 s respectively. The scorer saw ambiguous matches at 200.3 and 200.4 s, the final confirmed measurement at 204.4 s and no force excess in 114,800 samples. The recording SHA-256 was `434c315f8404f17e802643a3b12df0b62dd4d56c8f0c484cf5c2aee004ed43a6`.

Default corner waiting on B shortened the first three arrivals to 20.2, 114.3 and 146.4 s. The last confirmed measurement was at 160.8 s. The crossing took the guide completely out of view for ten scans. There were no confirmed wrong or ambiguous assignments. One of the 93,000 substeps exceeded an arm load limit. Recording SHA-256 was `6356be661343d5b48cd752fb922a796b61cb0cfffff671f486499732c4c4163b`. Neither recording showed overlaps in the camera checks or reversals in the cadence check.

The `campus18.zip` experiment uses navigation source `c796f29` and world `29ed3ab` with checkpoints. Archive SHA-256 is `0a56120b82a826063f0a6d756eede32d130ed3df562e64d3688eaa698ed23901` and file index SHA-256 is `3cb868dbefcc213ed6babeb19f720c94c1d8d16929269af51270ce07404a7292`. From its fresh extraction, run the current external `bash "$TOOLS/campus_guide.sh" "$ZIP"`. The wrapper selects default corner waiting, `--guard-merge` and `--turn-landing`. Only the guide trial enables these options.

The merge gate withholds an isolated centroid between two recently observed pedestrian predictions if neither prediction has another local explanation and the centroid is outside both inner cores. Both tracks remain in avoidance. On the 200–208 s restart this eliminated the two ambiguous assignments and the last confirmed sample was 207.9 s. The other restart, from 160 through 168 s, still lost the guide after 160.8 s.

The front arm now reduces its downward landing speed in proportion to the estimated lateral velocity at the roller during a slow turn. The factor cannot drop below one half. Braking, climbing, contact support and fast passage keep their original commands. From the same pre-impact state at 86.5 s the peak inner roller demand divided by its allowable load fell from 1.07885 at 86.624 s to 0.86682 at 86.636 s. The filtered lateral forces were 214.18 and 164.23 N. This is a paired component test over one second. The full mission must still pass every original limit.

### Observing a stopped pedestrian after occlusion

The second guide experiment `campus19.zip` uses navigation `c7a189f`, simulation `29ed3ab` and the same actuator commands as campus18. Its SHA-256 is `f74f30c9cb4f2f683eee7affd36d00e52bda0ff6a2e560a768c706415404b666`. Run the external `campus_guide.sh` as above on this fresh package. It selects `--shadow-search` in addition to the campus18 options. Both configurations use seed 0.

A closer walker masks the guide in the 160 s development checkpoint. The final partial view at 160.8 s leaves a transverse velocity estimate that drifts during the occlusion. When the measured points return at 162.0 s, the nearest is 68 cm from the predicted centre, outside the 60 cm maximum search radius. A truth comparison of the saved scans found no visible guide returns between 161.0 and 161.9 s. The controller does not receive this comparison.

The optional search applies to a known walker that has moved more than 50 cm and stayed within a 35 cm spot for 0.70 to 1.00 s at no more than 0.4 m/s at last sight. Longer stationary periods already use a stopping model. When the ordinary footprint has no returns and another recently observed pedestrian blocks the view, check a second footprint of the same radius around a possible stop after 350 ms. Require at least six recent points over 45 cm vertically, compact within one body diameter, and no competing track near the spot. All original association gates still apply. The secondary footprint cannot itself update the position or extend a track's lifetime.

A previously measured track needs two consecutive measurements to confirm a return after missed scans. If the first valid measurement is on the 1.20 s deadline, the option allows it to be confirmed on the next 100 ms scan. Both must have the same identifier, remain within 35 cm of the last sighting and pass the existing motion and fixed-map tests. This boundary case requires the first measurement's recorded secondary footprint, a stationary target estimate below 0.25 m/s, and no other pedestrian track within 80 cm of any of the three positions. Confirmation is logged only at the second scan. No prediction refreshes the deadline or proves an arrival.

For a paired six-second diagnostic, run the current external script from the extracted campus19 directory. Use only a trusted checkpoint matching SHA-256 `bbad56cf42ac3f7542568fcef491630506809a08883151d1664d409f06d4cf09`. The two invocations must be separate processes.

```bash
sha256sum --quiet -c SHA256SUMS
export PYTHONPATH=$PWD/mk3/autonomy OPENBLAS_CORETYPE=Haswell
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python "$TOOLS/campus_crossing.py" "$STATE" original.json
python "$TOOLS/campus_crossing.py" "$STATE" shadow.json --shadow-search
```

Each process recorded 60 scans, 3,000 force samples, no limit excursions and no contacts in the accepted substeps from 160 through 166 s. The original process had nine fresh measurements through 160.8 s. The optional search had 48 fresh measurements, with the original identifier first observed again at 162.0 s and confirmed at 162.1 s through 165.9 s. Conservative pedestrian clearance was 171.61 and 294.23 mm respectively. The parent recording remains disqualified by its earlier arm load failure. The restart filters begin at 160 s and exclude that earlier event. The two chassis motions diverge after confirmation. Neither restart can qualify as a complete run.

### Loss of identity in the lane

The complete seed 0 run with campus18 on B reached the café, bookshop and lane at 20.9, 104.1 and 137.6 s. It failed the fourth arrival. In 2,300 scans the independent audit found one ambiguity at 176.8 s and 516 incorrect identities. The longest continuous wrong assignment was 51.1 s. The recording SHA-256 was `1df6f6b04ac77d8c420a0baf254df0195a51e1d0ca1ba60d89dfae177a43c4fe`. All 115,000 load samples were in bounds. A separate cadence audit found 17 guide reversals between 141.96 and 145.72 s.

The seed 0 development package `campus20.zip` uses source `8935820`, world `29ed3ab` and the same actuator commands as campus19. Its archive SHA-256 is `daba93724d4fa987f8370dc8030cc2142717fbca46cb7b3b984fc1b7ee68dc44` and its file index SHA-256 is `6e572ce4b41cb8f56cd32602d61720935c1c8de3444425767a28cea0f6d7fba5`. The external `campus_guide.sh` selects two additional options.

* With `--hold-merge`, a pair that shared one return can continue to veto that centroid after a blank scan. The same two tracks must still have only that nearby candidate, retain their original last observation times and remain within their coasting lifetimes. No tracking deadline is extended. A fresh measurement of either track invalidates the pair stamp.
* With `--guide-stride`, a proposed reversal with a velocity dot product below −0.1 m²/s² initiates a pause of at least 15 actor ticks (0.30 s). The guide retains the original speed, route, wall checks, and passing rules. Only otherwise admissible steps count toward the pause. The run log records the number of pauses and proposals withheld. This changes the movement of a simulated pedestrian and is a distinct scenario.

A development restart at 140 s from SHA-256 `34733118d40f18aec5b5e58b6f97c2a648d5a440b4c1aaf18d95b65176c00e31` reproduced all 17 reversals in seven seconds. With the new scenario the guide had zero reversals through 149 s and the same peak speed of 0.90 m/s. A separate tracking-only restart at 175 s from SHA-256 `0055e3df144a61b3a7c9e915f2a2e5ebb30e561002cd80f68f572396df49b5ca` recorded no ambiguous, stale or incorrect identities through 186 s. Its last confirmed measurement was at 181.2 s, when two walkers again intervened. The robot entered search. No arrival may be inferred from these partial runs.

### Westerly lip of the culvert

A separate development experiment uses `--roller-edge` on daily_round. No existing package or recording has this option. The front inner roller hit the approaching side of the culvert in two slightly different restarts of the same seed. The ground rises by about 23 mm there, while the existing 40 and 80 mm rise estimates evaluated near the leading rollers reached only about 10 and 5 mm. An oblique lip is broadened in the height grid.

The additional check uses the existing signed difference of two 80 mm averages and removes the median grade over 0.6 m. It looks for a local maximum on either roller's path. The estimate and the existing two-map agreement test must both exceed the active edge threshold. The 5 cm planner map must be present. The crest must lie between 30 mm behind the tip and 30 mm plus 0.14 s of travel ahead. A positive conventional rise, a tyre edge and a forward speed of at most 0.30 m/s are also required. This threshold governs detection. The vehicle can accelerate after lift. Existing lift requests, rear support, the contact reflex, fast travel and larger obstacles keep priority. The pilot sees terrain estimates only.

Reproduce the geometry survey with `python mk3/autonomy/tools/campus_roller.py --out survey.json`. With `climb.py` SHA-256 `97e413bb67cace4f7871b2e6809f63390e2a199a5be228ea2e19de443ddfbf1e`, 4,464 paired profiles retained all original front and rear lift decisions that were positive. In 1,296 rising profiles with a second map the number of front lifts went from 565 to 858. All 293 additions were on rises of at least 15 mm. There were no changes in 2,160 cases with a blind second map or in 1,008 level or descending profiles, including transitions to gentler grades. Some original lift requests on downhill terrain remain. Both approaches miss part of the rising cases. These observations test the estimator, with simulated map blur and bounded sinusoidal noise of up to 1.5 mm.

For load measurements, extract the development archive `campus7.zip`, SHA-256 `96a867d078a6b56e6b97df8895eb514c45b4732e0e21d97da9fe46508975bdac`. The two trusted 940 s checkpoints have SHA-256 `e20d7913ae849375cc0f45863224ee698850159130ea43468ead91b1db49e130` (local restart) and `7877c6954948549cf7c514f2c468165b8f59371b5dd63539280d849d5c8da42c` (B restart). Each process resets the force filters at 940 s and retains the original mission prefix. Only the candidate `Footing.look` method is substituted for the second member of each pair.

```bash
work=$(mktemp -d)
cp mk3/autonomy/tools/descent/{compare.py,run.sh} "$work/"
cp mk3/control/climb.py "$work/guard.py"
(cd "$work" && sha256sum compare.py run.sh guard.py > SHA256SUMS)
cd "$CAMPUS7_ROOT"
bash "$work/run.sh" "$LOCAL_CHECKPOINT" "$work/local" 945 --roller-edge
bash "$work/run.sh" "$B_CHECKPOINT" "$work/B" 947 --roller-edge
```

Local comparisons on the same host yielded the following measurements. The 100 Hz inner-roller demand is the absolute lateral force divided by 250 N plus the in-plane force magnitude divided by 570 N. The front lateral limit at 15 Hz is 80 N. The repeated and absolute edge limits are 600 and 820 N. A single excursion above a repeated threshold is reported separately from an absolute limit failure.

| Checkpoint and filter samples | Inner demand before → after | Front lateral at 15 Hz (N) | Peak edge force at 100 Hz (N) | Extra lift decisions |
| --- | ---: | ---: | ---: | ---: |
| Local, 2,500 | 1.15285 → 0.57591 | 39.044 → 33.875 | 0 → 316.060 | 1 of 500 looks |
| B, 3,500 | 1.65126 → 0.61124 | 89.475 → 35.719 | 215.094 → 239.807 | 15 of 700 looks |

Each candidate restart produced a single continuous front lift and no excursions in the load counters. Edge loading increased in both windows. The local and B reference peaks occurred at 943.464 and 944.750 s, respectively. Their source checkpoints came from distinct trajectories after the 900 s restart. This experiment supplies no evidence of a complete successful tour or a validated film take.

On the original Intel Xeon host, the same B checkpoint reproduced the lateral failure at 89.49757 N. The candidate kept it to 35.663 N and reduced the 100 Hz inner demand from 1.65172 to 0.61318. The maximum measured normal contact between `tipFi` and `culvert` changed from 597.94 to 170.25 N, while edge loading increased from 215.04 to 267.93 N. Both AMD and Intel comparisons initiated lift at 944.732 s and ended it at 944.980 s. The result on each CPU is a separate pair. Differences between CPU traces remain.

### Distinguishing the guide and terrain packages

The guide tests added an optional turn-landing law that the daily pilot has never used. To compare the new terrain estimator with the previous daily pilot while preserving every other controller module, run the current packer with explicit commits.

```bash
python mk3/autonomy/tools/campus_bundle.py campus22.zip --nav 6c105d6 \
  --control e8dfe73 --climb 6c105d6 --world 29ed3ab --checkpoints \
  --table "$MASS_TABLE" --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
```

The archive SHA-256 was `84b43939d72a1f5e15fa670431ee2da8c3e3d0e2b069783688150184516dd320`. Its file index SHA-256 was `fa08d273fbaa01c23d83a8c556a24b2f3246e935771514e63bae3387da97ab71`. The WBC (`ccaf3d38cbd0`) and tyre law (`918d68e24264`) match the earlier daily recording package. Only `climb.py` changed in the fifteen model and controller files. The source of that individual module is recorded in `sources.txt`. A 0.2 s startup with both `--reverse-support` and `--roller-edge` yielded the same recording bytes on three runs, including two independent observations of 100 accepted load steps. The missing throw and incomplete mission were rejected. No full-mission claim follows.

The lane scenario package `campus23.zip` uses navigation `2fa6ace`, controller `8935820` and world `29ed3ab`. The archive SHA-256 is `99f91ff5fbf1c6362e1ab667d23cb709c4bef61ee6544abcd8918fc73ea47b5c`. The external `campus_guide.sh` selects `--lane-pass` on this package. It changes how a lane walker approaches the side they have already chosen to pass the robot. Once the pedestrian has waited and started the pass, the desired direction points toward a gap 20 cm beyond the 75 cm axle exclusion. All 35 cm stride probes and the existing per-tick clearance tests remain active. The guide, robot and street walkers get no direct changes from this option.

In a 140 s restart of the preceding guide scenario, the robot lost the guide at 161.7 s, eventually failing arrival four at 186.8 s. The next eleven scans contained no guide returns and the following one had only two points. The existing deadline remained 1.2 s. A paired development test from the 160 s checkpoint (SHA-256 `f682e8843463fbaa3f82ee06af4e14e3717c57460f237d79fa9f7df45fb0b010`) with the earlier lateral approach confirmed the original identifier at 162.8 s. At 182 s, the last accepted observation was at 181.8 s, with no incorrect, stale or ambiguous assignments. The new interval contained 11,000 load samples, no limit excursions and no pedestrian reversals. The conservative pedestrian gap was 157.1 mm. This partial scenario is a development check, with no proof of a fourth arrival.

### Campus24 development pilot

The two daily starts use seed 0, the 35.580 kg package and the same WBC and tyre law as campus17. All load limits and final braking checks apply. The versions below share the pilot's simulator and controller except for the terrain module, SHA-256 `a4e149b2edfeba6a0b5590aca49b927d2ee384a5e8711c99dbd4964e11aef366`. The lane experiment changes the behavior of simulated pedestrians. Keep its outcomes separate from the reference with the earlier walkers.

The archive SHA-256 is `1d30703966a23269d463619f6a4f90a8e440e7514a0f8f1d7892072b6b2aeab8`. The SHA-256 of SHA256SUMS is `6c283575fe369df4f870a70ee6b8d72b7bda5c1d8b48f2a4eb432f4594a9d409`. Rebuild from the repository with the same measured mass file.

```bash
python mk3/autonomy/tools/campus_bundle.py campus24.zip --nav 12184b7 \
  --control e8dfe73 --climb 12184b7 --world 29ed3ab --checkpoints \
  --table "$MASS_TABLE" --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
```

In each clean extraction, the command below starts both runs from rest. Keep the two directories separate on the same host. A restart is a diagnostic only. The first release check requires an independently measured ball impulse on both runs. The actor clock check reads the complete streams and verifies every duplicate at 60 Hz and every pedestrian displacement against the speed recorded at the native 50 Hz. The report retains reversals for review. The cuts carry the original recorded samples, the time of the cut and the actor clock identifier.

```bash
set -eu
export OPENBLAS_CORETYPE=Haswell OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
export PYTHONPATH=$PWD/mk3/autonomy
sha256sum --quiet -c SHA256SUMS
for out in tour replay
do
  status=0
  python -u mk3/autonomy/tools/campus_impulse.py daily_round --table mass_properties.json \
    --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b \
    --seed 0 --yield-ball --wait-throw --slide-round --reverse-support --paved-support \
    --roller-edge --lane-yield --lane-clearance --street-clearance --record --keep \
    --scan-step 8 --scan-step 9 --scan-step 10 --output "$out" > "$out.log" 2>&1 || status=$?
  printf '%s\n' "$status" > "$out.status"
  test -s "$out/impact.json"
done
bash "$TOOLS/campus_daily_proof.sh" "$CASE" "$ARCHIVE" "$TOOLS/manifest.json" tour replay validation
```

Here `CASE` is `daily40B` or `daily40C`, `ARCHIVE` is the original campus24 ZIP, and `TOOLS` is the extracted cuts8 kit (ZIP SHA-256 `5cee5cfd2e8add9b1374ff030e2de22f73fb0f44527c1fdd11b1477b5f7837dc`). The independent reference manifest SHA-256 is `8b9dbabcf8deea36cba2aef3b52904431978da05d2067ced5cd41f9acda461c7`. Retain both exit codes. A contact, including the planned throw, can produce a nonzero status. Any exception, missing artifact or failed verification leaves the case unresolved. The proof script enforces the two full mission verdicts, measures, files, source hashes and launch and contact conditions. A local 0.2 s start with 100 integration steps produced identical recorder bytes with and without the observer, and on an independent run. The two instrumented starts had 13 frames, ten distinct actor times and three repeated rows. Both retained the expected incomplete mission and absent launch findings.

#### Rear support on a rough descent

The paving flag outlasts a rough patch and reduces the lift threshold from 12 to 7 mm. At 662.8 s the apparent step measured 8.51 mm above a fitted slope while the raw 80 mm profile descended by at least 6.27 mm. A second lift of the loaded rear foot removed braking support. The original reverse check alone reproduced this overload.

`--paved-support` requires `--reverse-support`. It applies only in slow reverse at up to 0.30 m/s on a measured descent, before a lift or tactile reflex, with the tyre edge reading below 7 mm and no net rise over 80 mm. A lateral obstruction keeps priority. A positive planner reading below 3.5 mm and no raw 40 mm rise above 3.5 mm at either roller are necessary. As a separate check, seven-sample means 200 mm ahead of and behind the tip are compared with the support tangent. The absolute residual must be below 7 mm on every row and below 3.5 mm on each paired tyre and rear roller track. Only then can the ordinary slow-speed threshold apply to this look. Log these decisions in `reverse support.paved_vetoes`.

The earlier candidate using only the local and planner observations suppressed 271 of 851 rear lifts when the independent planner incorrectly reported 0.1 mm at a real rise. The 400 mm check restored all of them. Run `python mk3/autonomy/tools/campus_paved.py --out survey.json` for the 12,096 paired looks. Each of three planner conditions had 851 original and retained lifts over 2,304 approaches to rises and 56 over 1,728 approaches to drops and level ground. The small-map tests include a continuous sinusoidal grade on which the paving response does change. The survey describes detector decisions, including existing misses. It gives no force guarantee for arbitrary profiles.

The development restart at 660 s used checkpoint SHA-256 `50501c8f4bdd3bdee605d039001cfd1d754d32f8d6f4a861d670e0a14ee3b4f2` and 3,000 command steps on each host. Both modified cases retained the old WBC and enabled both terrain options. The front roller detector added zero lifts in 600 looks on this descent. Each had 57 paving decisions and one conventional reverse veto in 327 checks.

| Host and scenario | Peak soft100 (N) | Peak speed magnitude (m/s) | Steps with rear lift |
| --- | ---: | ---: | ---: |
| Intel Xeon, original | 879.9052 | 0.7977 | 200 |
| Intel Xeon, revised | 79.3267 | 0.4677 | 70 |
| AMD EPYC 7B12, original | 879.9051 | 0.7977 | 200 |
| AMD EPYC 7B12, revised | 79.3267 | 0.4677 | 70 |

The 570 N soft100 limit was unchanged. On the prior 630–636 s legacy restart the same revised terrain module retained the reduction to 152.550 N and 0.255 m/s with 25 conventional vetoes and zero paving decisions. None of these windows evaluates a complete tour.

#### Constricted market pass

At 900 s in the earlier B recording, two real walker tracks had fresh estimates. A proposed robot-only retreat was rejected by the terrain edge layer behind the rear tip. No safety limit was removed. The historical walker had already waited and selected the side of the robot occupied by the stall. In the optional `--lane-yield` experiment, after the usual wait and side selection, the walker checks a 700 mm longitudinal strip at offsets 0.80–1.05 m opposite the axle. Only a blocked first choice and a clear alternate side allow a new proposal. An oncoming or stopped person occupying that strip has priority. The 350 mm stride check, static and dynamic clearances and original speed bounds still apply. The `lane yielding` event logs a subset of the `lane clearance` holds and steering proposals.

The two paired 30 s windows used checkpoint SHA-256 `47f56f4317f2a1de30e54d440e5213ecb47beefcb2de46adb18e16681ebe16f8` (B, 900 s) and `646ccd6eb5f76cb81f21ce5cb128883a0e4321341f9ed745af6627b1d2a4ab86` (C, 800 s). B remained blocked with the historical walkers and reached the market at 927.0 s with the changed scenario. C arrived at 813.7 s with the historical walkers and 819.8 s in the variant. The conservative pedestrian gaps in the revised windows were 111.27 and 110.36 mm. There were no new contacts, overlaps, motion reversals or force excursions in either window. C retained the original contact and earlier overload in its parent record. These paired tests isolate the change to pedestrian behavior. A later full run still has to meet every mission and film criterion.

### Campus25 market closure

The 35.580 kg controller, simulator, limits, assigned waypoints and tyre law are identical to the campus24 case. The staged closure affects the market walkers. Their original steering treated the 3 m barrier as a single point for crowd avoidance. In a separate robot-only retreat experiment using the earlier walkers, the recorded 50 Hz telemetry shows 116 ticks with lane0 inside the barrier. The deepest observed penetration was 286 mm. The first occurred at mission time 868.42 s. Robot contact counts and the loose-object judge alone did not reveal this crossing.

The additional `--barrier-clearance` option lets an occupied footprint clear before placement. The existing trigger, dimensions, timeout and early removal after a turn still apply. The crossing test covers the whole 350 mm walking proposal, the cylinder radius and 50 mm of standing space on every side of the panel. Walkers retain their destination. A queued walker remains present to the robot and other pedestrians. The final score must include exactly one closure and reopening in that order. A delayed or missed event cannot create a passing result by deleting a required obstruction.

The diagnostic below requires the trusted 811 s checkpoint and the measured 68 s trajectory from the robot-only experiment. The code checks both digests. It holds the observer's robot path fixed in one pair and tests a further 22 initial walking phases at a stationary axle. All three lane walkers move at native 50 Hz. The historical replay placed the barrier at the original 864.4 s and reproduced lane0 within 0.697 mm. Its minimum signed separation was −285.65 mm. With the closure option the separation increased to 396.02 mm on the same recorded path. In the 22 other cases the longest deployment delay was 1.7 s, all panels were removed, minimum clearance to the panel was 63.40 mm and minimum clearance between walkers was 140.13 mm. These are pedestrian kinematics. Robot response and loads require the full closed-loop run.

```bash
python mk3/autonomy/tools/campus_bundle.py campus25.zip --nav 7dfc1ba \
  --control e8dfe73 --climb 12184b7 --world 29ed3ab --checkpoints \
  --table "$MASS_TABLE" --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
# In an extracted package with REPO pointing to the checkout with the bench
sha256sum --quiet -c SHA256SUMS
PYTHONPATH="$PWD/mk3/autonomy" OPENBLAS_CORETYPE=Haswell OPENBLAS_NUM_THREADS=1 \
  OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1 \
  python "$REPO/mk3/autonomy/tools/campus_barrier_bench.py" \
  "$STATE_811" "$ROBOT_RECORDING" --out barrier_checked.json
```

Use the paired campus24 commands above with the campus25 archive, the extra `--barrier-clearance` option, and the matching `daily41B` or `daily41C` case. Keep the two starts on the same machine. The package and analysis kit have separate manifests. The verifier's own index covers its scripts and the exact simulation reference, including both real starts. Check its digest before executing it.

| Input | SHA-256 |
| --- | --- |
| campus25.zip | `8677b5a58cd8c463251614b0e9ac57a34513ab106cbf98fbe57e99889a1813ca` |
| Simulation SHA256SUMS | `90ef70c1e125752cb519b6c27ae5f9e24ff9bac55ffb5207b42649891994e57b` |
| Reference manifest | `f739a8ebc84d6acab31b8773b9bdcc392a048b5747042118f489415c10c20216` |
| cuts10.zip | `91511c5cbb5cb515c02badd50dd77606195ed7f7bd14a9399a667567e4852187` |
| Verifier KIT.SHA256 | `62f1ce5964aa16dbf7f68f65034f50735f8e8ffebc05381e5b43752309e0bdc9` |

To reconstruct the analysis kit from a checkout and its two inputs, run the following command and check both digests. The analysis revision is `fe0eebe` (`344a0b9` on `main`). It supplies the proof driver and the additional velocity interval check after the simulation package was frozen. The simulator still uses its original package unchanged.

```bash
python mk3/autonomy/tools/campus_verify_kit.py campus25.zip "$MANIFEST" cuts10.zip
```

The verifier checks both complete actor streams and retains their digests in `actor_clock.json`. On that same source, `barrier.json` measures tick distances and bounds every interpolation interval including the neighboring tick on either side of deployment. It accounts for 1 mm quantization of each coordinate of both bodies. The `sweep.json` check separately tests the interpolation of the upright pedestrian cylinders against fixed scenery, plus all pairs of pedestrian strides in relative motion. If the rounded stationary-box distance is uncertain, it intersects the measured position intervals with forward and backward velocity bounds from the rounded speed and heading. A separating axis must bound the entire uncertain stride. The test covers the recorded cylinder and its linear interpolant. Dynamic furniture, impacts, drawn clothing and robot clearance have their own checks. No kinematic screen certifies these.

The new prefix again produced identical recorder bytes across the two observing runs and the passive baseline. The 100 steps agree with the campus24 start in every top-level recorder field except metadata. The 0.2 s mission is incomplete and flags both absent events. A separate 45 s synthetic fixture with a stationary robot exercised 2,701 frames, 2,251 native timestamps, 2,005 deployed samples and 63,000 relative walking intervals without a reversal. Neither exercise establishes end-to-end mission success.

#### Independent local D41 run with rebounds

Two fresh starts of the original campus25 package on one AMD EPYC 9V74, Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3 and SciPy 1.18.1 with single-threaded OpenBLAS Haswell produced identical uncut recording bytes. They are separate development results from the B and C machine cases. The local start profile uses the same options, a new CPU and interpreter description and an empty scan overlay step list. The depth sensors, LiDAR and navigation remained active. Both used the original 35.580 kg package, normal integration, seed zero, the closure guard and all documented campus25 mission and terrain options. D41 kept periodic checkpoints with limited retention. D41b began from rest again, with checkpoint saving off.

| Value | Result |
| --- | --- |
| Steps, assistance, falls | 20 of 20, zero, zero |
| Duration and travel | 1,370.4 s, 480.6 m |
| Arrival at home | 1,370.3 s, 0.26 m and −6.7° from the assigned dock pose |
| Peak parcel shock | 1.49 g |
| Recorded forces | 689,505 accepted samples, zero limit events |
| Robot and pedestrian | 130.07 mm nearest sampled geometry, 113.03 mm lower bound for navigation discs |
| Pedestrians | 68,520 native timestamps, zero reversals under the existing definition |
| Crossing the market | Closure at 834.9 s, arrival at 835.1 s, reopening at 871.3 s, west end reached at 1,114.9 s |

The simulation checks a pose at home. No connection to a charger is simulated. The market detour alone covered 102.2 m in 279.8 s. The daily task score passed, but both the generic contact screen and the special single-strike screen failed on **both** starts. The sampled geometric check reported no overlap in 523,122 exact distance checks. The independent swept check had a pedestrian-to-stall bound of just 0.000607 mm. These checks do not imply real-world safety.

One scripted 430 g football launch at 478.1 s produced two distinct shell contacts. The second observation channel on D41b recorded a five-second window including the original 1.1 s observer. Their accepted-step data agree throughout their common interval. The supplemental balance check covers 1,265 accepted states up to 10 ms after the final shell contact. It agrees with the 1,111 original ball poses at 500 Hz. The sums of the residual norms and discrete bounds are 0.00002864 and 0.00005722 N s respectively. No applied or passive forces were recorded in the checked interval.

| Surface | Contact times in the physical ledger, or solver interval | Peak normal N | Normal impulse N s |
| --- | --- | --- | --- |
| capL | 478.83725–478.84600 | 830.62 | 4.760 |
| rail30 | 479.25950–479.26825 | 328.26 | 1.868 |
| ramp | 479.60075–479.60975 | 697.61 | 4.004 |
| capL | 480.30425–480.31275 | 358.39 | 2.104 |

The shell times are the first and last samples with indentation. The table integrates the entire active solver interval for impulse. The ordinary onset ledger records 2.079 N s for the second shell contact because it omits forces within the non-penetrating margin. All four contacts and both definitions remain visible. The 60 Hz trajectory alone does not resolve either brief shell strike. Treat this as a completed simulated round with rebounds. It remains ineligible for a single-impact take.

For the replay, run the external `mk3/autonomy/tools/campus_rebound.py` from commit `0907319` in the same freshly extracted campus25 working directory layout as for `campus_impulse.py`. Use a new directory and the original arguments, omitting only `--keep`. The external script verifies the local package index and original observer, then records an additional passive solver trace. Run `campus_rebound_audit.py REPLAY_DIRECTORY --out BALANCE.json` on that replay. The ordinary checks in cuts10 remain unchanged. Bind the independent local CPU, Python and scan overlay settings in a separately named reference, preserving the original manifest and the nonzero verdicts. The paired review found no differences and the actor clocks match.

| Evidence | SHA-256 |
| --- | --- |
| Uncut recording, both runs | `1d77fab837bb4b36006696b22cff7af7468ad7076a1e5fb68f3fc84844708375` |
| Original metrics | `2df3237aa995a399ba42e03260d7305862955e2a27675a0d74f79d2d08dae786` |
| Replay metrics | `1c479452049415f7257ba76d5bde4556004e5f968a47e2264df6f02e7aced9b8` |
| Local diagnostic reference | `bb53ac57711875be7ef7b030b408b900a1817d1d301c39b7e6fa1578e4e74b43` |
| Extended observation | `cd21c9726f24d4020ecfc08a6e324094d2cf9d8afb3a5e14bc36b0980365815e` |

### Follow-me development case G42B

The Intel seed-zero case used campus23 (`99f91ff5fbf1c6362e1ab667d23cb709c4bef61ee6544abcd8918fc73ea47b5c`) at navigation revision `2fa6ace`, control `8935820` and world `29ed3ab`. The uncut recording digest was `5d3e5283b5c4d4031082e78a126baed17af8725811a694dbe05e7ffa3cd6312e`.

```bash
bash run.sh follow_me --seed 0 --guide-pass --lane-clearance --street-clearance \
  --aisle-priority --guide-skate --guard-merge --turn-landing --shadow-search \
  --hold-merge --guide-stride --lane-pass --record --keep --output panel/follow_me-0
```

All four destinations were reached at 20.9, 104.1, 137.6 and 202.6 s. The final observation at 202.7 s covered 101,350 force samples. There were 1,969 fresh observations in 2,027 scans, zero incorrect, stale or ambiguous confirmations, fresh identity at each arrival, and a longest gap of 3.5 s. The chord clearance bound was 155.11 mm. At 60 Hz the minimum sampled pedestrian-to-robot gap was 170.13 mm and the minimum sampled pedestrian-to-static gap was 3.26 mm at the market. The contact screen found no penetrations and the 50 Hz cadence screen found no reversals. These results apply to the cooperative guide, the specified pedestrians, the recorded CPU and this development seed only.

### Partial occlusion and fence turns, development cases G42C to G44

The AMD EPYC 7B12 run of the same G42 protocol reached three of four destinations. Its last accepted sighting was at 202.3 s. The fourth leg failed at 227.4 s after 25.1 s without a confirmed identity. The observer counted 1,989 fresh observations in 2,275 scans, with no incorrect, stale or ambiguous confirmations. The run is excluded despite a 113.57 mm chord clearance bound and no load flags.

Two independent robot options retain the 230 s deadline, the 1.2 s measured identity window, the 1.75 m following distance, the tyre law, the 35.580 kg controller and all pedestrian policies of G42. The first is enabled by both new development packages. The second is enabled by the latter package only.

- `--protect-sightline` asks the existing planner to pause for at most four seconds when a measured walker approaches along the sightline. Partial occlusion of a proven, standing pedestrian also vetoes a tracker correction if at least 60% of the return points fall in high cells occupied for more than two seconds. This happens before assignment. Other associations, obstacle avoidance, raw detections, coast lifetimes and identity deadlines are unchanged. A new patch still uses the range-dependent cluster test. At 204.9 s in the C200 diagnostic, four new returns were followed by 19 more on the next scan.
- `--visible-bend` uses only the connected part of the measured trail and a fresh sighting. If a fence interrupts the direct route, an observed turn must clear both lines of sight, stand at least 1.75 m from the guide and have at least 60 mm of measured footprint clearance including rims. The waypoint is an input to the existing planners. It never directly commands the drive.

| Package | Navigation commit | Archive SHA-256 | File index SHA-256 |
| --- | --- | --- | --- |
| campus26 | `bf4d0c3` | `59d742ba0dc03f3a044d94fcc4b3bfdc8f7ad85972748d89dcbaf83382f4dcec` | `a236da95665277d1d6013ab3fa324294d32f4eb9de5d4f20d99a3c2392cf93f3` |
| campus27 | `cf51a04` | `0d7b408fe7092b9a3614fd91cd1e98b668250515c1353c85aa8e0812db107d27` | `7abfe4ac504129156d462ce546a9ea7d3ce87aad137eada09a5859430bb9755f` |

Both use control `8935820`, world `29ed3ab`, the same explicit mass export and checkpoints. Use the launcher from a checkout containing these package digests. The bundled launcher predates its own archive digest.

```bash
REPO=$PWD
ARCHIVE=$(realpath campus27.zip)
python mk3/autonomy/tools/campus_bundle.py "$ARCHIVE" --nav cf51a04 \
  --control 8935820 --world 29ed3ab --checkpoints --table "$TABLE" \
  --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
mkdir fresh27
python -m zipfile -e "$ARCHIVE" fresh27
(cd fresh27 && bash "$REPO/mk3/autonomy/tools/campus_guide.sh" "$ARCHIVE")
```

Checkpoint diagnostics count earlier observations cumulatively. Additional force, contact and image audits cover just the specified interval. They are excluded from release and film evidence.

| Restart | Interval | Observation |
| --- | --- | --- |
| C040, campus27 | 40–55 s | The axle rounded the parapet. The first 120 proposed speeds included four negative speeds, versus 79 negative speeds in the saved reference. At 51.9 s the axle reached (15.193, 2.944) m versus (13.060, 1.860) m. The 7,500 force samples, 901 images and 18,216 distance checks showed no load flags or contacts. |
| C200, campus26 | 200–230 s | The last sighting was at 229.9 s. The 15,000 force samples and 1,801 images had no load flags, touches or penetrations. The fourth destination remained incomplete at the deadline. |
| B160, campus26 | 160–212.8 s | Three destinations. Last sighting at 187.6 s following a pause from 171.8 to 175.8 s and a second encounter. No load or contact flags. The previous successful G42B run remains distinct. |

### Two-way traffic in the guide trial

The short logs of the earlier G44B and G44C starts stop at 9.0 and 3.6 s. Neither has a recovered result. A new full campus27 run used the same guide options on an AMD EPYC 9V74, Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3, SciPy 1.18.1, OpenBLAS Haswell, one thread and seed 0. Keep this CPU separate from the AMD EPYC 7B12 case. The first run omitted the diagnostic checkpoints. A second start with checkpoints reproduced the same audit values to 200 s.

G44 reached the café at 20.1 s, the bookshop at 117.4 s and the lane at 149.6 s. It failed the fourth leg. At the market two walkers approached from opposite directions. The normal 100 mm arrival discs around both of their turnaround points fell inside the 750 mm minimum distance to the axle. The robot's deliberate pause ended with an immediate recovery maneuver. The last fresh guide measurement came at 207.4 s. There were 2,031 fresh observations in 2,300 scans, no wrong, ambiguous or stale confirmations, no load flags and no contacts. These counts do not excuse the missed arrival. The pedestrian chord clearance was 160.20 mm. The independent 60 Hz check examined 13,801 frames, with 146,920 distance checks, no overlaps and no pedestrian reversals on the 50 Hz clock. The recording SHA-256 was `c0150dbfd5f8387dd5306dfeb0f5b5ff67af722fbd5f15c4e7f434e313482a29`.

Two new opt-in changes are separate so that the robot and pedestrian assumptions can be tested independently.

* `--lane-queue` changes the simulated market walkers. A pedestrian approaching within 1.0 to 1.6 m of the robot waits when the entire destination disc lies inside the axle exclusion radius. This leaves an immediate escape route for somebody already alongside. The walker still has to reach the original point before reversing. Queue decisions count toward the existing lane holds. The command needs `--lane-clearance` on a guide run.
* `--yield-progress` is a robot option requiring `--protect-sightline`. During a requested sightline pause, restart the no-progress history if a fresh pedestrian measurement is less than 1.75 m behind the robot along the guide sightline, inside the ordinary slow passing width, and not receding faster than 0.2 m/s. This prevents a planned wait from immediately requesting a retreat toward that walker. The measured guide trail, trackers, local gates, identity checks and maximum four-second wait are unchanged.

The deadline remains 230 s. An alternative diagnostic that requested a lateral station reached the fourth waypoint at 222.3 s yet had no fresh guide measurement for 13.0 s at arrival. Reject that alternative. An earlier pause retained sight but remained blocked. Queueing alone retained sight to 229.9 s yet finished 2.848 m from the guide, outside the 2.6 m limit. An unrestricted progress reset during all intentional waits combined with the queue reached the market at 226.9 s from a restart at 200 s. The development package narrows that reset to occupied rear corridors. All checkpoint results are diagnostics. They retain cumulative identity figures and measure forces only over the new interval.

Build campus28 with the unchanged 35.580 kg controller and world. Use the launcher from a checkout containing the archive digest. The archive SHA-256 is `7a4608529b4a1345adfd55b3475c774e68ccc9a900a4b1678d231e49ecbf21e2` and the file index SHA-256 is `74df40009cdf59b1be43ce3a8cdfcb1054c4409c470a5f696d7289f963e62a93`.

```bash
REPO=$PWD
ARCHIVE=$(realpath campus28.zip)
python mk3/autonomy/tools/campus_bundle.py "$ARCHIVE" --nav a4e664f \
  --control 8935820 --world 29ed3ab --checkpoints --table "$TABLE" \
  --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
mkdir fresh28
python -m zipfile -e "$ARCHIVE" fresh28
(cd fresh28 && bash "$REPO/mk3/autonomy/tools/campus_guide.sh" "$ARCHIVE")
```

On the 200 s checkpoint (`0c721262ab048c4b5d0251936625b33113a6f0dd453461257b91a8579e503d5c`), the restricted reset and the queue reproduced arrival at 226.9 s. The two diagnostic streams of positions, motion proposals, command gate decisions and nearby tracks matched byte for byte. The 27.0 s interval had no failed load checks, overlaps, contact or pedestrian reversals. The cumulative 2,217 fresh observations included all four arrivals. This interval has no bearing on whether the earlier course changes when restarting from zero.

#### G45 seed-zero result

The complete uncut campus28 run from rest on the same local CPU reached the café, bookshop, west lane and market at 20.1, 117.4, 149.6 and 226.9 s. The recorder ended at 227.0 s. The four arrivals all had zero observation age. Of 2,270 scans, 2,217 were confirmed fresh and there were no stale, ambiguous or incorrect confirmations. The longest interval without a fresh return, including initial acquisition, was 3.5 s. All 113,500 accepted force samples passed the load screen.

| Measure | Result |
| --- | --- |
| Chord estimate for the navigation discs and pedestrians | 159.60 mm minimum |
| Recorded 60 Hz geometry | 13,621 frames, 142,185 exact distance checks, no overlaps |
| Nearest robot to pedestrian sample | 167.83 mm at 219.784 s |
| Nearest pedestrian to static object sample | 3.26 mm at 51.868 s |
| Conservative swept lower bound against static objects | 0.059 mm |
| Conservative swept lower bound between pedestrians | 138.44 mm |
| 50 Hz pedestrian cadence | 11,350 clock samples, zero actual reversals |

There were 1,063 turnaround holds out of 1,089 lane holds counted across the walkers. Twenty-six abrupt reversals were proposed and prevented by the existing stride check. The very small pedestrian-to-stall margin is specific to the simulator. No physical safety claim follows. The archive checks and individual screen return codes were retained separately. The original recording SHA-256 is `af5a3dde5d6dc5ededfd7cf5a4f19d730599ed5bbc594fbf3fd2c08c6649c1a3` and the metrics SHA-256 is `81c8fafd8dd3a3d65a2f2c0537920828c4fc381b9f8557df92b338ccba69377d`. For the additional swept check, run the packaged `campus_sweep.py` on the original recording with `PYTHONPATH=$PWD/mk3/autonomy`. Local checkpoint retention was limited to the last two states.

#### G45 camera perturbations

These are independent sensitivity tests. Keep the CPU, simulator, controller, map, actuator and sensor delays, camera orientations, actors and seed-zero world of the preceding G45 result. At simulator time zero, before any motion, replace only the instance of `simworld.Glass` with `Glass(camera_seed, sim.CAM_W, sim.CAM_H)`. Record the camera seed, the two biases, the random dropout probability and the glare direction as a diagnostic event. The model also redraws the noise and dark patches. Both perturbations retained full physics, force and identity checks. They omitted the 60 Hz trajectory. Their results therefore do not include the separate sampled geometry, swept pedestrian and cadence audits of G45.

| Depth seed | Front / rear scale | Random dropout | Glare heading (rad) | Arrivals | Result |
| --- | --- | --- | --- | --- | --- |
| 0 | 0.998993 / 0.996404 | 18.91% | −1.290 | 4/4 | Original G45 recording, final arrival at 226.9 s |
| 1 | 1.014391 / 1.002313 | 13.61% | −1.548 | 1/4 | Café at 20.2 s, congested turn at the parapet. Last observation at 119.1 s, order failed at 144.2 s. |
| 2 | 1.013282 / 1.004943 | 14.27% | none | 0/4 | False initial acquisition at 1.8 s. Last observation at 10.3 s, order failed at 35.3 s. |

The seed-one trial had 1,140 fresh observations in 1,443 scans and no ambiguous, stale or incorrect confirmations. The seed-two trial had 57 fresh returns in 354 scans, all attributed to identifier 15. **All 57 had zero people within 50 cm of the confirmed location.** The scorer records this as ambiguous. The zero wrong-person count applies only to unique matches to another walker. The loss of the intended guide is a failure even though the candidate kept appearing. Neither perturbed run reported a load excursion, contact or fall over its recorded window. The corresponding metrics SHA-256 values are `25dd2378476ac42aae97745634cd8cecd4d5b6f04b67a0b02fcb0dac88af9e89` and `0c78cb09a149a82fbf7d0f734c378601bc1a2d62839b3b10fd4130139ac4e756`. A successful seed-zero scenario does not establish reliable person following.

#### Selecting a departing guide

In the seed-two rerun, identifier 15 displaced 442 mm in four observations and met the ordinary moving-object filter. Its estimated centre then came back to within 31 mm of its starting point by 2.9 s. The track had no independent evidence of a change in free space. Meanwhile the actual departing guide became a measured pedestrian track near 3.5 s. A filter that simply counted successive observations could still accept the original false detection.

`--guide-departure` applies only at the start of a cooperative follow order using the confirmed policy. It preserves all tracks for avoidance. A candidate needs a current measured return, a registered survey and at least five hits. It also needs the tracker's LiDAR evidence of vacant space at the height of the object. This can come from rays through places it left, or earlier rays through the space it is now entering. Its displacement must exceed 0.5 m and reach at least 60% of the length of its sampled trail. It must move faster than 0.3 m/s and within 60° of the net displacement. A stationary person may remain unselected. The cooperative scene explicitly asks the guide to depart.

The survey must admit a line from the robot to the current centre and from the track's origin to that centre. These are visibility checks, with no permission to drive through an obstacle. The live terrain and command gates remain in force. A preliminary alternative using the live tall-cell mask at acquisition rejected the guide in all three six-second diagnostics. A person waiting in place can leave tall returns behind. Only one eligible track inside the normal 3 m radius can start the order. A second recently occluded track with free-space evidence inside the radius vetoes the selection. If the robot loses its map frame and discards the associated position, the same continuous order cannot initiate a second selection.

The six-second prototype tests used the original campus28 program with the proposed acquisition filter applied to the initial selection only. Their 10 Hz logs for seeds zero and one reproduced the original motion, command decisions and track observations byte for byte. For seed two, the first acquisition moved to 3.2 s. It had 23 fresh and zero ambiguous observations, versus 22 fresh and 22 ambiguous before the change. These prefixes do not establish an arrival. The production version also vetoes recent coasting competitors and reacquisition after a map reset. Its independent unit tests cover both vetoes, repeated fixed returns, oscillating centroids, two simultaneous candidates and map registration.

The campus29 archive uses navigation `e8c7e93`, control `8935820`, world `29ed3ab` and the same table and checkpoints as campus28. Archive SHA-256 is `0fa23dba4016f67244a3d5a133e72f94770885feb9e7c1d31cf58a56fa55a245`, file index SHA-256 is `78801c43812d88a69e8e90c00adb137443b5e1fda2e9823e57dd52c92c5a31fb`.

#### Following a measured detour around a parapet

The second camera perturbation can now acquire the departing guide. The first still encountered another problem near a parapet. At 38.0 s, the direct sightline crossed tall map cells. One measured corner point with two clear legs, near (14.82, 2.43) m, failed the footprint check by 40 mm. Another point near (14.25, 1.83) m had 74 mm of room, yet lacked a clear leg all the way to the current guide. Other available turns were on the trail behind the robot. The first variant remained on the wrong side of the fence, despite continued correct observations of the guide.

The optional `--guide-detour` requires `--visible-bend`. If at least one second of recent progress history shows the robot still within 100 mm, allow a four-second search for a longer measured turn. All proposals require a fresh guide observation, a reliable map registration and a blocked direct sightline. Starting at the guide, truncate history at the first gap over 800 mm. If the robot is within 500 mm of the remaining trail, look forward from the nearest point. Require a clear first destination with 60 mm of room including edge checks and at least 1.75 m separation from the guide. A third leg is possible if a later measured point 0.25 to 1.75 m away links the first destination and the guide. Each sightline must be clear of measured tall obstacles. Only the first destination is offered to normal motion planning. The second point grants no authority for a move. The existing obstacle, acceleration, terrain and progress gates stay in force.

A campus29 prototype made the first new motion proposals at 29.5, 37.8 and 39.1 s for depth seeds 0, 1 and 2. All three kept the guide through the first minute. The first perturbed case reached (13.81, 3.77) m by 59.9 s, versus (12.69, 1.55) m without this proposal. Shortened runs still return nonzero status. They cannot establish completion.

Campus30 packages the detour and the diagnostic `--depth-seed` option. Its navigation commit is `ddb2334`, with the same world, controller, table and checkpoints as campus28. The archive SHA-256 is `d4c1d616ec94725a165b2ed04f865e474ad8dc4f837e808a5acdd0c84100d12c` and file index SHA-256 is `9fcb54b63e6d4c2812012490b50580ad0984fc8fae5f54b15a60b85fbbc8e022`. The external launcher recognizes the archive digest. The new camera option changes only the independent depth model. The report checks both initial and final logs against independently regenerated camera parameters. The world seed remains zero.

```bash
REPO=$PWD
ARCHIVE=$(realpath campus30.zip)
python mk3/autonomy/tools/campus_bundle.py "$ARCHIVE" --nav ddb2334 \
  --control 8935820 --world 29ed3ab --checkpoints --table "$TABLE" \
  --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
for CAMERA in 0 1 2
do
  mkdir "fresh30-$CAMERA"
  python -m zipfile -e "$ARCHIVE" "fresh30-$CAMERA"
  (
    cd "fresh30-$CAMERA" || exit 2
    OPTIONS=()
    if [ "$CAMERA" != 0 ]; then OPTIONS+=("--depth-seed=$CAMERA"); fi
    bash "$REPO/mk3/autonomy/tools/campus_guide.sh" "$ARCHIVE" "${OPTIONS[@]}"
    printf '%d\n' "$?" > launcher.status
    PYTHONPATH=$PWD/mk3/autonomy python mk3/autonomy/tools/campus_sweep.py panel/follow_me-0/follow_me.json --out sweep.json
  )
done
```

As in G45, the local analysis recorded the uncut run without extracting clips. The local runs did not retain periodic checkpoints. The independent camera variants have a separate diagnostic flag in the initial settings and the final scenario events. A host should preserve each launcher status, including a failure, and report the full set of attempted seeds.

### Campus30 guide checks on AMD EPYC 9V74

The three 60 s prefixes from rest with depth seeds 0, 1 and 2 agreed with the prototype on logged decisions, identity checks and loads. Their 3,601 recorded poses and associated channels each agreed with the corresponding start of a subsequent full run. Each prefix is an incomplete mission. The geometric, swept-clearance and actor-cadence checks passed for all three prefixes and all three full runs. No full mission passed.

| Depth seed | Reached | Clock (s) | Fresh scans | Last confirmation (s) | Failure |
|---|---:|---:|---:|---:|---|
| 0 | 1/4 | 230.0 | 2265/2300 | 229.9 | Failed to leave the ramp in time. Regression from campus28 on this host. |
| 1 | 3/4 | 226.9 | 1959/2269 | 201.7 | Lost the guide for 25.1 s. Filtered front longitudinal load of 602.23 N at 101.152 s exceeded 600 N. |
| 2 | 3/4 | 209.4 | 1806/2094 | 184.2 | Lost the guide for 25.1 s. One front impact counted, below the absolute limit. |

There were no stale, ambiguous or incorrect confirmations in these six runs. Measurements of the same target are correlated. The three seeds are development cases and provide no independent estimate of generalization. In the nominal case both the robot and its guide paused prior to the new turn proposal. In the perturbed cases one lane walker overlapped the guide in plan for all 1,512 poses after the last confirmation in each recording. In 497 and 1,508 poses respectively this overlap covered the guide's entire bearing interval. This is a geometric proxy from the robot centre, ignoring heights and mast offset. It does not reconstruct the detector's line of sight. The GYRA-Suivi archive retains these failures and the uncut trajectories. The campus28 demonstration and the sealed film remain separate.

### Development studies G48–G50, separate from the film

The 600 N front longitudinal limit was unchanged. On the first perturbed trajectory G48 used the campus30 navigation with `climb.py` from `12184b7` and the D41 roller guard for diagnosis only. This is outside the accepted guide combinations. That guard did not trigger in 10,600 checks. A 100–103 s restart reproduced the original peak exactly. Global lateral skate proposal reduction to 0.20 m/s produced 328.23 N, a global 0.20 m/s drive cap produced 51.45 N and setting the low-speed tip threshold to the rough-paving setting everywhere produced 64.73 N. First inner-roller contact with the north pavement came 0.282, 0.938 and 0.550 s later, respectively. All three global changes can affect other motions. They are diagnostic comparisons only.

The optional `--guide-approach` requires `--guide-skate`. For a sharp lip h the horizontal projection of the contact normal of a roller of radius R is sqrt(h(2R-h))/R. Estimate the speed of each centre under turning by the norm of (v-yω, xω), conservatively using the full planar value for an oblique approach. This ignores suspension motion and the orientation of the lip. Require a positive local crest with a corroborating planner-map edge on the same roller and use the smaller mapped height capped at 12 mm. The reference normal speed is 0.1695 m/s, from 0.30 m/s on the existing 7 mm paving threshold and a 40 mm radius. An extra lift requires a mapped lip above 7 mm, sufficient projected speed and available rear support. Exclude reverse, hover, emergency braking, an active feel reflex and climbs. This estimate cannot bound force. With this local change the same restart reached 87.84 N at most, with inner contact 0.258 s later. With the new code disabled the original reference channels agreed exactly. In a separate synthetic map survey `tools/campus_approach.py`, 10,368 pairs yielded 1,574 additional lift decisions. None was added on level ground, a drop or a blind secondary map. In 194 of 648 trials with 12 mm rises and a second map the tip remained down. This includes slow and poorly aligned cases. The original D41 and film packages are unchanged.

The G49 prototype restricts the optional detour. The first turn proposal needs at least one second of measured guide motion history indicating at least 0.35 m/s. On the original 60 s seed-zero prefix the logged decisions, forces and identity measures agreed with the successful route's earlier departure test. A separate kinematic traffic projection held the robot and guide at their recorded poses, reconstructing market walkers at 50 Hz. A lane change alone led to negative robot margins in two cases. Waiting before a short overtake and checking both sides together reduced the longest plan-view total occlusion on the two perturbed paths from 1.42 and 25.10 s to 0.22 and 0.56 s, but increased it from 0.14 s to 0.62 s on the nominal path. Linear interpolation and actor timing led to as much as 0.68 m of baseline walker path error on that path. These projections are exploratory. The GYRA-Approche archive retains the controls, measurements and source scripts.

The optional `--guide-traffic` requires `--lane-queue` and `--lane-pass`. This changes the **simulated market walkers** and is an explicit scenario assumption. They estimate overtaking room from 20 actor intervals of observed axle motion. If the next turnaround leaves less than the normal exclusion radius and one stride once abreast, they can wait 0.30 s before reconsidering. At an obstructed pass they check for space on the other side using the daily walker's existing alternative-side test. Each hold and steering proposal is audited. The robot still sees only its own measured tracks. No runtime ground truth goes to its association or navigation logic.

Campus31 combines these options. It pins navigation and terrain to `ba58a34`, the rest of the controller to `8935820` and the world to `29ed3ab`. The archive SHA-256 is `9b48d3bf6fba0ffa023a3fbfc322d4b740bfea7c6290d01176a6a0bd8b951895` and the file index SHA-256 is `84b8f60efda0e17ab3f18e1f7a3a66080524e116197856baa2653c909997b622`. Use the separate trial launcher from the repository. This entry point creates no film clips and records no checkpoints.

```bash
REPO=$PWD
ARCHIVE=$(realpath campus31.zip)
python mk3/autonomy/tools/campus_bundle.py "$ARCHIVE" --nav ba58a34 \
  --control 8935820 --climb ba58a34 --world 29ed3ab --checkpoints --table "$TABLE" \
  --sha256 5698285755351ff12f6341d153fcc7dc0b3fc13c95bb164dd946ca8bc5b3953b
mkdir fresh31
python -m zipfile -e "$ARCHIVE" fresh31
cd fresh31
for CAMERA in 0 1 2
do
  bash "$REPO/mk3/autonomy/tools/campus_guide_trial.sh" prefix "$CAMERA"
done
```

These three 106 s preflights are deliberately incomplete. Review their status files, aggregate reports, identity and load logs first. Use `full` instead of `prefix` only for separate 230 s attempts. The launcher retains test failures in status files. No trial is accepted from a script's exit status alone.

### Campus31 regressions and campus32 bounded recheck

The three 106 s preflights of G50 were incomplete and screened as such. They passed the separate geometry, sweep and cadence checks, with no incorrect, stale or ambiguous confirmations. Seed 0 agreed with G45 on all compared physical channels. Seeds 1 and 2 departed from their G47 controls at 42.268 and 43.368 s. At 106 s the base offsets from those controls were 6.84 and 2.95 m respectively. Neither the roller guard nor market walker modifications had intervened. In the G47 traces the robot had used a second interval to negotiate the turn starting at 42.1 and 43.2 s respectively, while the guide was waiting. The movement rule in G50 prevented this. No G50 full trials were started. The uncut prefixes, logs and comparisons are retained in GYRA-Guide31.

In G51 an extension of at most four seconds can follow a moving interval when the same track is now waiting. A turn must still have been proposed during the previous second for this track. A second waiting extension is prohibited. A fresh measurement, the standstill condition, map registration, sightline and clearance checks are still required for the new interval. The extension cannot prolong the identity deadline or change the allowed mission duration.

Campus32 changes only navigation to `9ffd224`. Rebuild it as for campus31 with `--nav 9ffd224 --control 8935820 --climb ba58a34 --world 29ed3ab`. The archive SHA-256 is `02a7989aaa726e9d577b74edb205b092092698477a8ae9ce9158cfaca4ab0244`, index SHA-256 `512f8f5b47bc98d38634c16dc4ae2543d343147118a2b0ecfdf571ce38847184`. The same external trial launcher accepts this package.

### Campus32 guide results on this host

In three separate 106 s preflights, the nominal physical channels agreed with G45 and the second perturbed case agreed with G47. The first perturbed case agreed with G47 up to its first recorded divergence at 96.668 s. Its front longitudinal peak through 106 s was 167.01 N. The difference in trajectory precedes the lip. The isolated 100–103 s mechanical comparison and the full runs answer different questions.

All three independently started full runs agreed with their preflights on all 6,361 recorded poses and compared channels. The measured clearance, sweep, cadence and load screens passed in each. All runs had zero stale, ambiguous or incorrect confirmations. One of three missions passed.

| Depth seed | Reached | Clock (s) | Fresh scans | Last confirmation (s) | Outcome |
|---|---:|---:|---:|---:|---|
| 0 | 3/4 | 209.1 | 1798/2091 | 183.9 | Failed after 25.1 s without confirmation. Regression from G45. |
| 1 | 3/4 | 230.0 | 2046/2300 | 210.4 | Timed out at the market. |
| 2 | 4/4 | 212.4 | 2066/2124 | 212.3 | Passed. Fresh measurements at all four arrivals. One counted front impact within the absolute and repetition limits. |

The GYRA-Guide32 archive contains the full panel, including both failures. The nominal loss illustrates why line-of-sight projections alone do not validate tracking. An independent 189 s replay agreed through 11,341 recorded poses. A diagnostic restart revealed at most two LiDAR points and at most one depth return within 34 cm of the last estimated centre at each scan from 184.1 through 186.4 s, in the logged height band. At 186.5 s the avoidance tracker again measured the same ID. The 1.2 s confirmation deadline had elapsed, so this could not safely renew the order. The earlier G45 success and the later G51 seed-2 success involve different programs and are not a two-seed pass of one build.

### Rechecking an oncoming walker at the end of a voluntary pause

The market diagnostics in GYRA-Passage use local states at 180 s. Independent reruns from rest reproduced the three campus32 recordings through 189, 217 and 189 s. Each unmodified restart matched the original positions, pedestrians, speeds and commands at every common sample. Recorder origins differ. The comparison excludes the unpaired first sample, cumulative travel integrals and rendered omni-wheel turns and lists the differences in compressed first poses for stationary furniture.

After a deliberate sightline pause, the no-progress response could immediately request a retreat. In the nominal run this happened at 183.5 s, just before a walker crossed the sightline. Resetting progress whenever the same oncoming walker was freshly measured nearby during this pause completed the nominal and first perturbed windows. It also caused a regression in the second perturbed window. The robot missed the guide after 202.3 s and the mission failed. Four short walking-policy variants in the same archive were set aside.

Campus33 adds a robot option `--yield-front`, requiring `--yield-progress` and `--protect-sightline` in the cooperative guide mission. It only acts on the last 10 Hz scan of an existing pause. Both the guide and the same oncoming walker must still be measured. The walker must remain ahead in the slow passing corridor, within 1.5 m of the robot, and be receding along the sightline at most 0.2 m/s. The distance is the pedestrian neighbourhood of `Autonomy._stuck`. Only the no-progress history is cleared. This does not alter pedestrian behaviour, extend a pause, add a sighting, remove an obstacle, or change identity or mission deadlines. The front crossing event logs the time of each reset. A missing measurement at the last scan vetoes the reset.

The three diagnostic restarts with this final-scan rule reached the fourth waypoint at 217.9, 213.3 and 213.3 s. The resets were at 183.2, 187.9 and 203.7 s respectively. These are development windows. They do not establish success from rest or a success rate on unseen cases.

Build campus33 as for campus31 using `--nav edd7283 --control 8935820 --climb ba58a34 --world 29ed3ab`. Archive SHA-256 `8ebd3de81d9ee1611330061e69ad68fcefe9f1b079571f6b659c083713b00ced`, index SHA-256 `8888326d22efa57c0cfdd5ce0f22e3c06f99d00d22f3fbd87790f0916f9e3a6d`. The external launcher `tools/campus_guide_trial.sh` selects the extra option and a 189 s preflight only for this index. The earlier packages retain their original options and 106 s preflights. A preflight is incomplete by design and still records unsuccessful mission and aggregate results.
