# Localisation and mapping (mk3/slam/)

| file | |
|---|---|
| `data.py` | what the estimator gets: scans, IMU, wheel angles, mounting. Also the faults put on top of a recording (`disturb`) |
| `lio.py` | LiDAR-inertial-wheel odometry: Kalman filter carried on by the IMU (200 Hz), held by the wheels, corrected by registering each de-skewed scan (10 Hz) with small_gicp |
| `loops.py` | recognises a place seen before, from either direction: pieces of 10 m of way seen from above, compared over all shifts and headings, then registered |
| `slam.py` | takes loops only when two of them agree, balances the whole way (gtsam), throws out what does not fit |
| `reloc.py` | put down anywhere in a known map: where am I, or "not sure" |
| `mapper.py`, `MAP.md` | the map in pieces for autonomy/, and the agreed interface |
| `odom.py`, `score.py` | run it over a recording; score it. score.py is the only file that opens the truth |
| `cast.py`, `drives.py`, `alike.py` | scans with glass, mixed points and wheel angles; other routes; streets of equal houses |
| `test_slam.py` | quick checks, about a minute |

## Ready-made parts and their licences
Used: small_gicp 1.0.1 (MIT; its wheel brings libgomp, GPL with the runtime library exception, which allows this use), gtsam 4.3.0 (BSD). Compared: RKO-LIO 0.4.3 (MIT; built in: tsl_robin_map MIT,
Eigen MPL-2.0, Sophus MIT, oneTBB Apache-2.0, spdlog MIT; list from its cmake/dependencies.cmake), KISS-ICP 1.3.0 (MIT). None of them is copied into the repository.

RESULTS_GO_HERE
