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

## What was measured, and under what faults
Everything in simulation. The drives are full physics (`drives.py`), the scans are cast from where the sensor was at every moment (Mid-360, 200,000 rays/s, 2 cm noise), people walk, slabs knock. On top of that, all at once
("all faults"): LiDAR turned by 0.3 deg about each axis and shifted by 5 mm against its believed mounting, IMU clock off by 5 ms, gyro scale wrong by 0.5 %, mast with 0.2 deg play each way and 0.5 mm too high, IMU shaken by
1 m/s2 rms, wheels 1 % bigger or smaller than believed, windows that let the beam through, mixed points at edges, IMU offsets as in the data sheet of the BMI088. Size of the mast play from its tolerances; clock, shaking, windows and mixed points are assumed.
Only `score.py` reads the truth. Thresholds were chosen on the tuning drives; test drives are run once with frozen code.

### Counted test drives
Running since 22 Dec, 21:00; which ones and why is in `../handoff/slam.md`.

### Tuning drives (373 m daily round there and back; 274 m other streets)
| | round | other streets |
|---|---|---|
| drift over 10 m / 100 m (rms) | 0.40 / 0.15 % | 0.41 / 0.24 % |
| heading, rms over 100 m / largest | 0.13 / 0.58 deg | 0.28 / 0.70 deg |
| off at the end, nothing closed | 0.28 m | 0.28 m |
| tilt of the map against gravity after 5 / 20 / 60 s / largest later | 0.93 / 0.31 / 0.44 / 0.70 deg | 1.70 / 0.10 / 0.08 / 0.62 deg |
| 20 s without any scan at 1 m/s (filter version 4) | farthest off 0.94 m | 1.91 m |

Loop closure on the same two drives (piece of way: 10 m; a loop counts as false when it is more than 0.5 m or 5 deg off):
| odometry | loops taken / possible | false | at places passed twice, median, before -> after | closed map cells more than 0.3 m off a true wall, before -> after |
|---|---|---|---|---|
| as it is | 25 / 24, 13 / 16 | 0, 0 | 0.26 -> 0.02 m, 0.22 -> 0.02 m | 0.3 -> 0.3 %, 0.3 -> 0.3 % |
| 1 % worse on purpose | 23 / 25, 14 / 16 | 0, 0 | 1.53 -> 0.03 m, 1.26 -> 0.03 m | 12.1 -> 0.7 %, 9.9 -> 0.8 % |
| 3 % worse on purpose | 21 / 26, 12 / 16 | 0, 0 | 4.72 -> 0.06 m, 3.86 -> 0.06 m | 32.8 -> 8.9 %, 29.3 -> 14.5 % |
| carried 20 m, noticed | 20 / 23, 15 / 16 | 0, 0 | found itself again in both; end 0.11 and 0.13 m off | not looked at |

At 3 % the parts of the way that are passed only once stay bent between the loops: up to 1.1 and 2.5 m off in places. That is what the last column shows.

### Standing start
At rest the offset of the accelerometer and a tilt look the same (20 mg are 1.1 deg). Half a turn on the spot tells them apart. Four starts, tilt in deg without -> with the turn: after 20 s 0.50 -> 0.32, 1.19 -> 0.48, 0.95 -> 0.50,
0.29 -> 0.22; largest between 20 and 60 s 1.62 -> 0.74, 1.33 -> 0.61, 1.28 -> 0.63, 1.75 -> 0.50. The calibration file of an earlier drive (`cal=`) does the same without a turn: 1.08 -> 0.23 after 20 s (one drive).

### Slip of the pose while creeping at 0.2 m/s
How far a point 0.8 m away moves in the odometry frame although it stands still; largest of two drives of 245 s, mm:
| | 2 s | 5 s | 10 s |
|---|---|---|---|
| street, both sides | 18 | 23 | 35 |
| nothing upright on the right half | 29 | 57 | 72 |
| nothing upright at all | 55 | 123 | 160 |

`sure` (1 sigma by the filter's own reckoning) is too hopeful by itself: the largest slip was 2.9 / 5.2 / 6.2 times as much within 2 / 5 / 10 s.

### Compared
RKO-LIO 1.1 to 3.0 % over 100 m on the older test drives 101 to 103 and a tilt of up to 11 deg on 104; KISS-ICP fails on them. Cause not found, not looked for further.

## What it cannot do
- A copy of a street, with the real one never seen: it takes the copy. Nothing in the scan speaks against it, only the odometry can. With both in the map it says that it is not sure (`test_slam.py`).
- Carried away without noticing: no false loop, but it does not find back by itself. The robot must notice that it was lifted.
- LiDAR mounting: turns about the two level axes are found well, the turn about the vertical weakly; a shift is not estimated at all.
- No other town was tested: the same small quarter, never more than 20 m from the round.
- Run time: 33 to 60 ms per scan on one core of shared machines under load. On the robot's Orin NX: not measured.
