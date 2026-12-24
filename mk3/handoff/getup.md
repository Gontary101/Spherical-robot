# Guided recovery on surveyed pavement

This bench tests one staged release from rest on a static, level campus site. Hold the folded robot until a recent standing survey and a stationary stereo observation agree on its pose and clearance. The simulation starts at release. It omits the support fixture, the transfer between survey and release, and any unexpected fall. Hardware timing, impact resistance and general recovery remain open.

## Reproduce

From the repository root with the simulation dependencies, SciPy and GNU patch installed, use a fresh output directory for each run. Include the C7 archive under `mk3/autonomy/tools/c7`, the full `mk3/demo/world` data and the film scripts. Run each audit with the same numerical libraries and checkout as its take. Packet replay requires exact equality.

```sh
unset GYRA_MK3_MASSES
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
base=mk3/bench/getup
python "$base/tests.py" -v
python -u "$base/take.py" out100 --roll 100 --seed 1 --lag-ms 150 && python -u "$base/audit.py" out100
python -u "$base/take.py" out99  --roll 99  --seed 2 --lag-ms 150 && python -u "$base/audit.py" out99
python -u "$base/take.py" out101 --roll 101 --seed 3 --lag-ms 150 && python -u "$base/audit.py" out101
```

The snapshot builder copies the guided `spec.py`, simulation sources and arm collision shapes byte for byte, pinned to commit `30a80e1`. Its model contains the active 35.5804 kg CAD table. The builder copies C7 control into the output directory, applies `braked.patch` there and adds the packet consumer, estimator and registration modules. It leaves released controllers untouched. The autonomy stack includes the retracted LiDAR correction from `88ce09d`. Preserve the entire result directory.

* `snapshot/manifest.json` fingerprints sources and generated files. The audit compares a second clean build before importing the recorded snapshot.
* `survey.npz` and `recovery.npz` store the inertial and encoder packets, raw LiDAR and stereo observations, estimates, commands, motor speeds, delivered torques, C7 torque calculation, bus voltage and current. The controller reads the packets. It never receives simulated position, absolute heading, localization fix or terrain truth.
* `getup.json` is the unedited Recorder output. `actual.npy` holds the true motion for scoring. `evidence.json` binds those files and both packet archives to the snapshot. `audit.json` reports the replay, loads, timing, shot checks and current film rejection reason. An audit failure leaves the source measurements intact.

## Release and braking

At 100°, the folded body loses about 44 mm of centre-of-mass height, releasing about 15 J. Waiting for the first 2.5 s of mapping misses the opposite-side impact near 1.5 s. The separate 3 s standing survey supplies a recent local map. Its final twenty scans are matched to a gravity-levelled stereo pair before integration starts. The fit searches all headings in 4° steps, refines four candidates and rejects sparse, poorly constrained, ambiguous or nonlocal matches. The accepted fit needs at least 60 points, 75% inliers within 120 mm, clipped RMS at most 55 mm, a 40 mm lead over other directions and a horizontal offset within 160 mm.

The preflight also requires rest, stowed arms and mast, room to open the arms, a half-metre clear radius and C7 permission on the surveyed ground. A fresh controller retains the normal obstruction veto until the first delayed range update arrives. Subsequent 10 Hz map deliveries carry their age from acquisition. At 150 ms transport, the oldest map is about 250 ms old, below the 300 ms expiry. The IMU and encoder loop runs at 2 ms.

A clear diagonal of at least 1.4 m chooses the reaction direction. Near a vertical axle the swing angle is singular, so the raised wheel drives toward 2.35 rad of integrated axial gyro motion. The loaded wheel damps absolute spin. The catch limits commanded torque to 15 N m and inhibits further drive above 17 rad/s on the high wheel. After the catch, pitch follows a filtered momentum estimate. The folded rolling approximation gives angular momentum about the ground proportional to 3.362 times absolute wheel rate plus 0.523 times pitch rate. Converting to relative encoder speed gives a pitch-rate multiplier of 1.156, rounded to 1.20 in feedback. The switching thresholds and gains are empirical. C7 handles settling, unfolding and standing.

At every tick the bench compares the active 48 V model with C7's own two-pack calculation at the same four shaft speeds and requested torques. C7 uses 65 mΩ series resistance and a 100 A current ceiling. Any change in delivered torque aborts the take. The audit reconstructs the bus independently from the recorded speeds and regenerated commands. This equivalence applies only to the recorded operating points.

## Nominal 100° check

The active branch run used seed 1 and 150 ms delay. Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3 and SciPy 1.18.1 produced snapshot SHA-256 `779353228a824c060866850e55d17ca34ac0a6faa10baf3cb58e82609f3bb458`.

| Measurement | Result |
| --- | --- |
| Registration | 225 points, 27.64 mm RMS, 118.81 mm runner-up |
| Unfold and drive | 4.66 and 6.81 s after release |
| Left and right wheel peak at 100 Hz | 1,378.34 and 1,060.41 N, zero overload events |
| C7 loaded bus | 45.289 V minimum, 2.711 V sag, 41.708 A peak |
| Replayed survey and recovery | 1,500 and 4,000 commands, zero differences |
| Maximum position and heading error | 49.82 mm and 5.13° |
| Minimum swept clearance | 101.0 mm folded, 113.2 mm extended |
| Storyboard window | 163 frames from 0.61 through 7.36 s |
| Initial and final lean | 82.27° and 0.012°, standing throughout the last 12 frames |
| Pitch in the window | −75.73° to +52.71°, no pitch claim in the shot |

The clearance audit subtracts the largest measured displacement from each map centre through the next delivery, 5 mm of rounding and a full 50 mm cell diagonal from the mapped hazard distance. It applies a 316 mm folded radius and 630 mm extended radius, including the 185 mm pivot offset, 400 mm arm, 46 mm lateral offset and 40 mm tip. It checks the initial preflight interval too. All contacts were on pavement. The repeat-load margin is only 61.66 N.

The first replay on one shared CPU used median and 95th percentile CPU times of 141 and 395 ms for map ticks and 0.63 and 4.19 ms otherwise. The fixed delay assumes sufficient throughput and excludes backlog. Verify measured end-to-end deadlines on the target processors before any physical release.

## Film status

The audit compares active and candidate tables, compiled bodies, tyre law, recorded controller fingerprints and campus solids. It runs the existing load, contact, trajectory, duration and shot-claim checks. The unmodified `filmspec.fit` still reports missing frozen CAD at the time of this test. The storyboard also names historical C7. A final shot requires frozen geometry, a reviewed release of the exact candidate, the corresponding storyboard selection and full film verification including camera checks. This bench grants no film approval.
