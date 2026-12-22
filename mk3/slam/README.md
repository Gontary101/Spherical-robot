# Localisation and mapping (mk3/slam/)

Step 1, odometry: measured, with one open fault (the vertical, below). Loop closure, relocalisation and the map in pieces follow; nothing of them exists yet.

| file | |
|---|---|
| `data.py` | what the estimator gets: scans, IMU, mounting. Also the faults put on top of a recording (`disturb`) |
| `lio.py` | our LiDAR-inertial odometry, called lio here: Kalman filter carried on by the IMU (200 Hz), corrected by registering each de-skewed scan (10 Hz) with small_gicp |
| `odom.py` | runs an odometry over a recording: `lio`, `rko` (RKO-LIO), `kiss` (KISS-ICP) |
| `score.py` | the only file that opens the truth |
| `cast.py` | scans from a recorded drive with glass and mixed points; without these options the same bytes as `autonomy/tools/scans.py` (compared on 4 scans) |
| `drives.py` | other routes for `autonomy/tools/drive.py` |
| `test_slam.py` | no truth is opened by the estimator; same poses in a folder without truth; IMU part alone against a known motion |

## Ready-made parts and their licences
Used: small_gicp 1.0.1 (MIT; its wheel brings libgomp, GPL with the runtime library exception, which allows this use). Compared: RKO-LIO 0.4.3 (MIT; built in: tsl_robin_map MIT, Eigen MPL-2.0,
Sophus MIT, oneTBB Apache-2.0, spdlog MIT; list from its cmake/dependencies.cmake), KISS-ICP 1.3.0 (MIT). None of them is copied into the repository.

## Results
All in the simulated quarter (flat boxes; the same streets in every drive), full physics, with people. "Error over 10 / 100 m": mean over all pieces of that length, as in KITTI, in brackets 95 %.

**Test drives**: four, new seeds 101 to 104, out and back, 0.7 / 1.0 / 1.0 / 1.4 m/s; settings frozen before, each run once, ALL faults at once.

| run | way | error at the end | farthest off, level | over 10 m | over 100 m | heading, rms over 100 m / largest (deg) | ms per scan, median / 99 % |
|---|---|---|---|---|---|---|---|
| 101 lio | 357 m | 0.12 m = 0.03 % | 0.77 m | 0.79 (1.48) % | 0.36 (0.73) % | 0.10 / 0.50 | 41 / 83 |
| 102 lio | 356 m | 0.19 m = 0.05 % | 0.89 m | 0.72 (1.27) % | 0.37 (0.67) % | 0.13 / 0.68 | 33 / 63 |
| 103 lio | 358 m | 0.55 m = 0.15 % | 0.37 m | 0.80 (1.24) % | 0.40 (0.76) % | 0.16 / 0.48 | 39 / 87 |
| 104 lio | 358 m | 0.26 m = 0.07 % | 0.35 m | 0.79 (1.29) % | 0.34 (0.61) % | 0.24 / 0.90 | 46 / 84 |
| 101 RKO-LIO | 357 m | 11.99 m = 3.36 % | 12.37 m | 1.21 (4.06) % | 3.02 (8.21) % | 5.29 / 16.84 | 51 / 182 |
| 102 RKO-LIO | 356 m | 7.11 m = 2.00 % | 7.28 m | 1.14 (4.36) % | 2.35 (5.49) % | 4.32 / 12.47 | 46 / 149 |
| 103 RKO-LIO | 358 m | 4.89 m = 1.37 % | 3.86 m | 1.00 (1.81) % | 1.09 (2.83) % | 1.78 / 6.08 | 54 / 196 |

**Tuning drive** (first 373 m of `round`, seed 0; lio.py was never tuned, voxel 0.2 / 0.3 / 0.5 m give 0.05 / 0.04 / 0.11 % over 100 m on clean data)

| data | lio, over 100 m | RKO-LIO, over 100 m |
|---|---|---|
| clean | 0.04 % | 0.68 % |
| glass and mixed points | 0.09 % | 1.05 % |
| these and clock, mounting, gyro scale | 0.33 % | 0.95 % |

**The faults and where they come from.** Glass lets the beam through (windows put into all facades) and mixed points at edges: my models, no data sheet. IMU 5 ms late; LiDAR mounted 0.3 deg
about each axis and 5 mm along each axis otherwise than believed; gyro scale 0.5 %; IMU shaken by 1 m/s2 rms: assumed. Play of the mast 0.2 deg, jumping with the push: the body agent's worst case from
the tolerances. Most of the error is the assumed MOUNTING error: seen from the body it is always the same, 0.5 to 0.65 % sideways and upwards (0.3 deg is 0.52 %), and so it cancels on
a round. That is why the end is ten times better than any piece of 10 m. The error at the end is therefore no measure of quality here.

**FAULT OF lio.py, OPEN: its map is not level.** It takes the vertical from the first scan (0.1 s) and the drives begin while the robot speeds up: the map leans 13 to 15 deg against gravity in every
run. My scoring lays the first poses on each other and hid it. Drift compares relative movements and is not touched by it, but "up" is wrong for kerbs, edges and slopes. The filter's own gravity
vector is right (0.27 deg off after 10 s, 0.01 deg after 20 s; one run, clean data); it is not used for levelling yet. To do: start from a standstill, level the map, score against gravity, new drives with a
standstill at the beginning and new seeds.

RKO-LIO leans too (up to 3.3 deg on 60 s of clean data, though it starts level). Neither its gravity setting (200 and 2000 the same, 20 diverges) nor the accelerometer offset explains it (without offset it
gets worse); cause not found. Its start-up phase must be off (`init=0`): it expects a standstill, and in motion it takes 10 deg/s for the gyro offset; with it on, all its numbers are useless.

Not tested: other streets than these, rain, a crowd all round the robot, a second noise seed on the same drive, the Orin NX. The times are one core of a rented server. A slower core would not
keep the slowest scans under the 100 ms between two scans; how fast the Orin is, is not known.

## KISS-ICP: fails here, cause not found
It has no IMU. On 60 s: 4 % over 10 m and 24 to 36 deg per 100 m at its best settings; on 373 m 6.2 % at the end. Tested and ruled out: the time stamps (it scales them itself, same
output), the ground points (without them it gets worse, and one point-to-point registration started at the true pose is off by 6 mm, planes by 4 mm), its matching threshold
(0.3 m instead of 2 m: 4.0 instead of 4.3 %). A run on scans de-skewed by the IMU was stopped after 69 minutes without a result. The robot has an IMU; we do not need it.
