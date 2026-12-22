# Localisation and mapping (mk3/slam/)

Step 1, odometry. Loop closure, relocalisation and the map in pieces follow; nothing of them exists yet.

| file | |
|---|---|
| `data.py` | what the estimator gets: scans, IMU, mounting. Also the faults put on top of a recording (`disturb`) |
| `lio.py` | our LiDAR-inertial odometry: Kalman filter carried on by the IMU (200 Hz), corrected by registering each de-skewed scan (10 Hz) with small_gicp |
| `odom.py` | runs an odometry over a recording: `lio`, `rko` (RKO-LIO), `kiss` (KISS-ICP) |
| `score.py` | the only file that opens the truth |
| `cast.py` | scans from a recorded drive with glass and mixed points; without these options the same bytes as `autonomy/tools/scans.py` (compared on 4 scans) |
| `drives.py` | other routes for `autonomy/tools/drive.py` |
| `test_slam.py` | no truth is opened by the estimator; same poses in a folder without truth; IMU part alone against a known motion |

## Ready-made parts and their licences
Used: small_gicp 1.0.1 (MIT; its wheel brings libgomp, GPL with the runtime library exception, which allows this use). Compared: RKO-LIO 0.4.3 (MIT; built in: tsl_robin_map MIT, Eigen MPL-2.0,
Sophus MIT, oneTBB Apache-2.0, spdlog MIT; list from its cmake/dependencies.cmake), KISS-ICP 1.3.0 (MIT). None of them is copied into the repository.

## Results
TABLE

## KISS-ICP: fails here, cause not found
It has no IMU. On 60 s: 4 % over 10 m and 24 to 36 deg per 100 m at its best settings; on 373 m 6.2 % at the end. Tested and ruled out: the time stamps (it scales them itself, same
output), the ground points (without them it gets worse, and one point-to-point registration started at the true pose is off by 6 mm, planes by 4 mm), its matching threshold
(0.3 m instead of 2 m: 4.0 instead of 4.3 %). A run on scans de-skewed by the IMU was stopped after 69 minutes without a result. The robot has an IMU; we do not need it.
