# Localisation and mapping (mk3/slam/)

Start with the [shared scan experiment](SWEEPS.md) and [paired motion results](../evidence/motion/). Earlier C5 drives below use historical data. For those versions see [recovery instructions](../README.md#recover-earlier-work).

| file | |
|---|---|
| `data.py` | what the estimator gets: scans, IMU, wheel angles, mounting. Also the faults put on top of a recording (`disturb`) |
| `lio.py` | LiDAR-inertial-wheel odometry: Kalman filter carried on by the IMU (200 Hz), held by the wheels, corrected by registering each de-skewed scan (10 Hz); cuts the track when it is carried or lost |
| `faces.py` | the voxel map: two Gaussians per cell, one for each side a surface was seen from, and the registration against it (numba) |
| `loops.py` | recognises a place seen before, from either direction: pieces of 10 m of way seen from above, compared over all shifts and headings, then registered |
| `slam.py` | takes loops only when several of them agree (two to four, the more the odometry speaks against them), balances the whole way (gtsam), throws out what does not fit |
| `reloc.py` | put down anywhere in a known map: where am I, or "not sure" |
| `mapper.py`, `MAP.md` | the map in pieces for autonomy/, and the agreed interface |
| `odom.py`, `score.py` | run it over a recording; score it. score.py is the only file that opens the truth |
| `cast.py`, `drives.py`, `alike.py` | scans with glass, mixed points and wheel angles; other routes; streets of equal houses |
| `together.py`, `joint.sh` | this folder and autonomy/ at work together in the town; not yet seen to the end with version 3 |
| [Shared sweeps](SWEEPS.md) | optional common acquisition for the filter and planner, paired tilt residuals and latched monitoring |
| `test_slam.py` | quick checks, about a minute |

## Ready-made parts and their licences
Used: small_gicp 1.0.1 (for the normals and the registration of loops; `faces.py` does the same sums as its voxel map and its optimiser, written anew, no code taken over; MIT; its wheel brings libgomp, GPL with the runtime library exception, which allows this use), gtsam 4.3.0 (BSD). Compared: RKO-LIO 0.4.3 (MIT; built in: tsl_robin_map MIT,
Eigen MPL-2.0, Sophus MIT, oneTBB Apache-2.0, spdlog MIT; list from its cmake/dependencies.cmake), KISS-ICP 1.3.0 (MIT). None of them is copied into the repository.

## What was measured, and under what faults
Everything in simulation. The drives are full physics (`drives.py`), the scans are cast from where the sensor was at every moment (Mid-360, 200,000 rays/s, 2 cm noise), people walk, slabs knock. On top of that, all at once
("all faults"): LiDAR turned by 0.3 deg about each axis and shifted by 5 mm against its believed mounting, IMU clock off by 5 ms, gyro scale wrong by 0.5 %, mast with 0.2 deg play each way and 0.5 mm too high, IMU shaken by
1 m/s2 rms, wheels 1 % bigger or smaller than believed, windows that let the beam through, mixed points at edges, IMU offsets as in the data sheet of the BMI088. Size of the mast play from its tolerances; clock, shaking, windows and mixed points are assumed.
Only `score.py` reads the truth. Thresholds were chosen on the tuning drives; test drives are run once with frozen code.

### Three versions
**Version 3 is the code in this folder** (next section). Versions 1 and 2 are here for comparison; what is said about them further down stays as it was counted.

**Version 1** is what the seven counted drives below say (commit d648a4a). **Version 2** is version 1 with three things more: the track is cut when the robot was carried or has lost it (next section but one), two faces per map cell, and a
faster registration of loops (first against thinned clouds, at most 10 steps each; same loops, a look into the whole map 1 to 3 s instead of 8 to 26 s of one core). The figures that count for version 2 come from the drives 251 to 254, which nobody
had looked at before it was frozen. The seven drives run once more with it are marked "drives known".

Why two faces: coming through a gate the robot sees the far side of a wall that it has mapped from the near side. With one Gaussian per cell the two sides are one surface, and the pose is pulled over by the thickness of the wall. Seen in tuning drive 154
at the gate of the yard: 15.9 cm off within 2 s, with two faces 2.3 cm.

Both on the same three tuning drives with hands on the robot, only where nobody touches it, all faults, told when the wheels carry nothing (slip: how far the pose moves within 2 s against the truth):
| | 151 round, 358 m | 154 blocks, 407 m | 153 yard, 100 s of it (a) |
|---|---|---|---|
| drift over 10 m, rms (95 %), version 1 -> 2 | 0.42 (0.79) -> 0.39 (0.73) % | 0.42 (0.89) -> 0.37 (0.71) % | 1.44 (4.91) -> 1.19 (4.85) % |
| over 30 m | 0.34 (0.70) -> 0.31 (0.63) % | 0.30 (0.61) -> 0.27 (0.58) % | - |
| over 100 m | 0.16 (0.32) -> 0.16 (0.31) % | - (cut too often) | - |
| slip within 2 s: 95 % / 99 % / largest, mm | 23 / 39 / 99 -> 20 / 31 / 51 | 25 / 63 / 135 -> 22 / 38 / 116 | 127 / 249 / 500 -> 93 / 253 / 484 |
| places with more than 50 mm | 2 -> 1 | 6 -> 4 | 8 -> 8 |
| ms per scan, median / 99 % (one core of a loaded machine, both at the same time) | 82 / 233 -> 76 / 226 | 90 / 246 -> 89 / 242 | 99 / 303 -> 121 / 441 |

(a) Let fall on a slope at 130 s, the robot toppled and rolled down it for 20 s, up to 100 deg over; all slips above 150 mm that are left are from there and from a later fall. Slips at the gate of 154 (122 mm) and at 54 s (107 mm) and at 436 s of 151 (99 mm)
are gone with two faces. Those that are left, largest movement of the pose against the truth within 2 s:
| | mm | place (m) | what the robot was doing |
|---|---|---|---|
| 154, 86 s | 116 | 37.8, 9.0 | had fallen after the hands let go: getting up from 70 deg, turning at up to 156 deg/s |
| 154, 230 s | 52 | 24.8, -25.8 | driving at 0.9 m/s in a bend (20 deg in 2 s) |
| 151, 408 s | 51 | 25.3, -26.3 | the same place in another drive: 0.5 m/s, bend (21 deg, at most 69 deg/s) |
| 154, 469 s | 63 | 59.1, -37.5 | driving at 0.6 m/s, leaning 9 deg |
| 154, 481 s | 51 | 58.4, -31.4 | driving at 0.3 m/s, leaning 9 deg, a turn of 68 deg/s |
| 153, 142 to 153 s | 484, 297, 143 | 48, 0 | rolling down the slope after the fall, up to 190 deg/s |
| 153, 162 to 202 s | 70 to 114 | 51, 3 | falling, getting up, or leaning 15 to 36 deg on the slope, nearly on the spot |

The cause of the four slips of 51 to 63 mm is not known. Two of them lie at the same place in two drives, which points to the place; not looked into.

### Version 3 (counted 23 Dec, frozen with what came out: the code in this folder)
What is new:
1. **A loop has to prove more, the more the odometry speaks against it.** Two loops that agree are enough only where the odometry can be off so far in earnest: 1 m + 1 % of the way since then and 4 deg + 0.3 deg per root metre (`slam.LIKELY`; 2.6 times the worst seen in 5549 pieces of 100 m).
   Further away it takes four that agree, over 25 m of way, and more than contradict them.
2. **After a cut** three agreeing loops that have seen 10 m of ground join the two sides: "provisional" (it may drive locally, at most 0.5 m/s, no edges, no stairs, and never says "arrived"). Four over 25 m: "sure". One loop alone is never enough any more, not even if it says the same as the odometry's guess across the cut: in a street of equal houses it would confirm a wrong guess.
   Only a real contradiction counts against a loop, not one that cannot be compared (the fault of version 2).
   **For "sure" only loops count whose piece fits nowhere else on all the ground known** (`Slam._lone`), and while it is provisional every piece is compared with the whole map. So a joining at the wrong place stays provisional, and gives way to three loops that agree elsewhere if one of them leads to a place that is there only once.
   (This rule came last, on 23 Dec at 13:42 UTC: without it 4 of 4 wrong joinings became "sure" after 35 to 70 m, 30 m wrong, and stayed so.)
3. **The false cut at the smooth street front is gone**: what the scans pull counts in full only along directions that the scan itself fixes to 5 cm.
4. The filter needs less than half the time (below). Its poses are the same: on two whole drives, 116 and 154 (8218 scans), at most 3e-13 m apart.

**Streets that look alike, 6 new towns (seeds 41 to 46), run once** (before the rule of `_lone`; what that changes and what not: below). As for version 2: 0, 1 or 3 things per 10 m of street, odometry error 0.3 or 2 % of the way.
| | runs | loops taken | false | knew its place again |
|---|---|---|---|---|
| as it is | 36 | 1258 | **1** | - |
| cut, carried 20 m after 330 m | 36 | 347 | 0 | with 3 things all 12, after 125 to 165 m, "sure" after 145 to 180 m; with 0 or 1 thing none of 24 |

- The false one (seed 41, 1 thing, 0.3 %) is not a wrong house: it lies 0.63 m too far along the street (the limit is 0.5 m). The map was never more than 0.27 m off in that run. No loop led to a wrong house: version 2 had 8 such loops in 4 of 36 runs, on towns 31 to 36.
- With 0 or 1 thing the robot says to the end that it does not know where it is. That is meant so: nothing there tells one house from the next.
- "Sure" does not mean exact far from known ground: with 2 % error of the odometry (about ten times what was measured) it was up to 8.3 m off on new ground, without any false loop.

**Wrong guesses on purpose, ordinary streets** (carried 0.5 to 8 m while IMU and wheels say it stood still; two tuning drives, a start every 7 m, 15 m driven on): 492 tries, 190 joined, **0 at a wrong place**; largest difference 0.38 m, none joined by fewer than three loops.

**The table that matters most: how many things there must be to tell the houses apart** (bins, bushes, parked things per 10 m of street, both sides together; all equal houses, 8 m each, streets 30 m apart).
| things per 10 m | carried 20 m, noticed, driven on to the end (about 300 m): found its place | wrong guess made on purpose, new towns 51 to 56: tries | joined within 15 m | of these at a wrong place | "sure" at a wrong place |
|---|---|---|---|---|---|
| 3 | **18 of 18**, after 120 to 165 m, "sure" after 135 to 250 m | 30 | 0 | 0 | **0** |
| 1 | 0 of 12, and it says so | 65 | 3 | **3** | **0** |
| 0 | 0 of 14, and it says so | 120 | 8 | **8** | **0** |

- Carried and noticed: towns 41 to 46 and, with 3 things, once more 51 to 56 with the final rule (189 loops, 0 false; one of the six was sure only after 250 m).
- Wrong guess: carried 4, 12 or 24 m while IMU and wheels say that it stood still. **All 11 joinings were wrong, by 30 m: the next street.** All 11 stayed "provisional" for the 100 to 150 m driven on. So the firm mark, never "sure" at a wrong place, holds in 215 tries; but
  a provisional place in a street of equal houses is worth nothing.
  How far that carries: only these 11 joinings put the rule to the test (and the 4 below, on which it was made), each for 100 to 150 m. 0 of 11 still allows up to about 1 in 4.
  The number of tries was cut down for time (20, 10 and 5 a town for 0, 1 and 3 things; carried and noticed only with 3 things and 0.3 %) after a part of town 51 had been seen; the rule was not touched.
- On the tuning town 33 the same tries, a start every 14 m: with 3 things 220 tries, 44 joined, 0 wrong; without things 112 tries, 7 joined, 4 wrong by 30 m. These 4, driven on to the end (378 to 552 m): sure after 35 to 70 m before the rule of `_lone`, provisional to the end with it.
- What the rule changes for ordinary streets (two tuning drives, 8 wrong guesses, both rules side by side): all 8 became sure with both, 7 at the same metre, 1 after 55 instead of 50 m. From provisional to sure 20 to 45 m of driving; provisional after 10 to 125 m, because new ground says nothing.
- What it cannot change: 6 of the 72 runs above were done again with the final rule. All 6 are the same to the last bit up to "provisional", 5 to the very end; the sixth was sure after 230 instead of 165 m. So the table of the towns 41 to 46 stands.


**New drives in the town, once, seeds never used** (town 4b6fca2ecd38, controller c5, all faults, nobody touches the robot):
| | 271 round | 272 facades | 273 blocks | 274 back |
|---|---|---|---|---|
| way | 357 m | 274 m | 403 m | 360 m |
| drift over 100 m, rms (95 %) | 0.20 (0.39) % | 0.23 (0.55) % | 0.21 (0.51) % | 0.20 (0.41) % |
| drift over 10 m, rms | 0.37 % | 0.45 % | 0.43 % | 0.39 % |
| heading over 100 m, rms / largest | 0.25 / 1.00 deg | 0.16 / 0.54 | 0.14 / 0.62 | 0.18 / 0.77 |
| tilt after 20 s / largest later | 0.16 / 0.72 deg | 0.47 / 0.64 | 0.20 / 0.78 | 0.09 / 0.62 |
| off at the end, before -> after closing loops | 0.26 -> 0.07 m | 0.10 -> 0.07 | 0.28 -> 0.07 | 0.40 -> 0.07 |
| at places passed twice, median, before -> after | 0.15 -> 0.01 m | 0.16 -> 0.02 | 0.15 -> 0.01 | 0.17 -> 0.02 |
| **false loops / loops taken** | **0 / 19** | **0 / 10** | **0 / 31** | **0 / 18** |
| largest movement of the pose against the truth within 2 s | 52 mm | 40 mm | **116 mm** (a) | 52 mm |
| false cuts | 0 | 0 | **1** (a) | 0 |

(a) At 306 s the robot was stuck at (38.0, 6.7), its wheels turning, for about 15 s; the pose slipped by 116 mm and the filter began a new track although nobody had carried it. It had its place again after 10 m and 18 s, "sure" after 35 m and 49 s, at most 0.79 m off.
So one false cut in 30 minutes of ordinary driving (version 2: one in 72); the one in drive 114, at the smooth street front, is gone.

**Taken up, carried, let fall** (new drives 261, 262, 263; 12 events; LiDAR open, and the same with the LiDAR covered while in the hands):
- Noticed every time, after 0.1 to 0.8 s, the pose at most 0.04 m off until then. 0 false loops of 84. While it says that it knows its place it is at most 0.76 m off.
- **Found its place again in only 2 of 12, open and covered alike (after 25 and 45 m); in the others it says until the next event or the end (0 to 75 m of way) that it does not know.** With the LiDAR open that is a step back: version 2 found it in 8 of 12 (other drives), because one loop was enough for it.
  That one loop is what goes wrong between equal houses. In 263 the robot ended against a tree after the event at 220 s, lay there for about 8 minutes trying to get up, and fell again when it came free at 760 s: the track was cut four more times (230, 762, 781, 785 s), the pose slipped by up to 97 mm, and it never knew its place again.
- So after a fall or after being carried the robot stands until a person drives it on: neither slam/ nor autonomy/ has a drive that searches by itself.


**Time per scan**, 1500 scans of drive 112, by the clock, on an EPYC 7B13 (24 threads) on which other jobs ran at the same time (load as written): upper limits, not quiet figures.
| | median | 95 % | 99 % | over 100 ms |
|---|---|---|---|---|
| version 3, 1 thread (load 7) | 21.9 ms | 29.4 | 34.8 | 0.2 % |
| version 3, 4 threads (load 10) | 18.1 | 26.3 | 29.4 | 0.1 % |
| version 3, 4 threads, 3 busy neighbours and other jobs (load 19) | 26.5 | 37.8 | 43.5 | 0.1 % |
| version 2, 1 thread (load 22) | 40.3 | 63.7 | 73.5 | 0.6 % |

Four threads gain little: use one. **Orin NX, estimated, not measured:** one thread of it is 1.4 to 2.4 times slower (Geekbench 6 single core, uploads of users: Orin NX about 710 to 913, EPYC 7B13 1240 to 1711), so about 31 to 53 ms (median) and 49 to 84 ms (99 %) of the 100 ms between two scans.
Loops and map run beside it, in their own process: 4 to 5 % of one core of that machine in an ordinary drive, 15 % with one cut, 9 to 65 % in the drives with hands, because while it does not know its place it compares with the whole map. On an Orin core that is up to 1.6 cores by the same estimate: it may then be late, nobody waits for it.

### Counted test drives (version 1)
Seven drives with seeds never used for tuning, frozen code, once. Which ones start with half a turn on the spot was decided before any result. No map given beforehand, people and slabs on the way, stairs left out.
| | 112 round | 215 blocks | 116 bench | 213 back | 217 yard | 111 round (a) | 114 both |
|---|---|---|---|---|---|---|---|
| way, start | 358 m, stands 2.5 s | 404 m, half turn | 247 m, 2.5 s | 359 m, half turn | 176 m, half turn | 357 m, 2.5 s | 718 m, 2.5 s |
| drift over 100 m, rms (95 %) | 0.20 (0.45) % | 0.25 (0.50) % | 0.29 (0.59) % | 0.22 (0.42) % | 0.19 (0.44) % | 0.18 (0.39) % | 0.20 (0.40) % |
| drift over 10 m, rms | 0.46 % | 0.51 % | 0.52 % | 0.39 % | 0.57 % | 0.40 % | 0.44 % |
| heading over 100 m, rms / largest | 0.27 / 1.48 deg | 0.22 / 0.50 | 0.12 / 0.53 | 0.18 / 0.48 | 0.16 / 1.30 | 0.24 / 1.34 | 0.34 / 1.50 |
| tilt after 20 s (mean of 1 s) | 0.20 deg | 0.28 | 0.17 | 0.45 | 0.19 | 0.15 | 0.29 |
| tilt later: largest; share of the time above 0.5 deg | 0.79; 4.1 % | 0.66; 3.3 % | 0.69; 2.6 % | 0.69; 5.4 % | 1.33 (b); 4.0 % | 0.65; 1.7 % | 0.67; 3.9 % |
| off at the end, before -> after closing loops | 0.56 -> 0.06 m | 0.39 -> 0.12 | 0.21 -> 0.08 | 0.18 -> 0.04 | 0.11 -> 0.02 | 0.42 -> 0.10 | 0.72 -> 0.05 |
| at places passed twice, median, before -> after | 0.25 -> 0.02 m | 0.37 -> 0.02 | 0.10 -> 0.02 | 0.18 -> 0.02 | 0.04 -> 0.02 | 0.20 -> 0.02 | 0.39 -> 0.02 |
| odometry 1 % worse: end | 1.12 -> 0.05 m | 0.85 -> 0.11 | 1.28 -> 0.11 | 0.61 -> 0.10 | 0.87 -> 0.05 | 0.74 -> 0.12 | 2.03 -> 0.08 |
| 3 % worse, two seeds: end | 2.72 -> 0.11, 9.62 -> 0.11 m | 2.21 -> 0.54, 7.91 -> 0.13 | 3.55 -> 0.14, 8.91 -> 0.08 | 2.02 -> 0.21, 9.05 -> 0.12 | 2.43 -> 0.18, 3.87 -> 0.08 | 2.38 -> 0.17, 8.72 -> 0.04 | 4.97 -> 0.12, 7.45 -> 0.10 |
| **false loops / loops taken** (these four) | **0 / 76** | **0 / 100** | **0 / 79** | **0 / 82** | **0 / 56** | **0 / 79** | **0 / 313** |
| map cells more than 0.3 m off a true wall, as it is | 0.7 -> 0.7 % | 1.3 -> 0.3 | 0.7 -> 0.7 | 0.6 -> 0.6 | 0.5 -> 0.5 | 0.6 -> 0.6 | 2.6 -> 0.5 |
| the same, 1 % / 3 % worse | 3.6 -> 1.2, 30.5 -> 18.8 % | 9.6 -> 1.9, 42.1 -> 24.3 | 11.9 -> 3.3, 58.5 -> 34.9 | 5.0 -> 1.6, 32.0 -> 25.1 | 13.3 -> 0.6, 46.0 -> 14.2 | 3.1 -> 1.0, 27.7 -> 18.2 | 11.6 -> 0.9, 40.6 -> 17.4 |
| carried 15 m, NOT noticed (old rule, c) | 0 false, not found back | 0 false, not found back | **1 false loop**, not found back | 0 false, not found back | 0 false, not found back | 0 false, not found back | 0 false, not found back |
| carried 15 m, noticed (c) | found, 0.09 m off | found, 0.12 | **not found, 8.1 m off** | found, 0.42 | found, 0.31 | found, 0.10 | found, 0.05 m off |

All seven together: 0 false loops of 785 in 28 runs; with the odometry never worse than 0.29 % over 100 m the loops leave 0.02 to 0.12 m at the end. Counting the carried runs too, one false loop in 42 runs (116, not noticed).

(a) Its odometry had been run once before, with an older filter. (b) While the robot fell over at the loading ramp (x 57.95, y -31.3) and got up again (48 to 51 s; cause: below, at drive 254); outside of that 0.68. (c) The keyframes of 15 m are taken out afterwards. In 116 this set-up tilted the
rest of the odometry by 13 deg, because the robot stood on a slope at the cut; a filter that knows the vertical cannot do that. The eight loops it had found were all right, but were thrown out. The false loop came from a piece of way half
before, half after the jump. Both led to the rule in the next section; the numbers stay as they fell.

213 had 20 s without any scan at 1 m/s in a further run: farthest off 0.40 m (0.40 without), 0.13 m at the end, 19 loops, none false. Extra row, outside of the seven and of every mean: 113 (back, without the turn) had been dropped before any
result, but a job list ran its odometry all the same: 357 m, 0.18 % over 100 m, 0.18 m off at the end, tilt 0.44 deg after 20 s, at most 0.68.

### The cut: carried, fallen, or lost
The track is cut when the last map can no longer be trusted: a new piece of map begins and no loop may use points from both sides. From the cut on `Mapper.sure` is False and there is no place in the old map: the robot says that it does not know
where it is, until the two sides are joined. That takes a place that fits by itself (score above 0.78 instead of 0.70) and better than every other place it can have got to since the last sound moment (2 m/s times the time). **Version 3 asks for three such loops that agree, and has no way with one loop any more (above).** Version 2, whose numbers follow in this section, asked besides for either
- one witness that knows nothing of the scans' fit: IMU, wheels and scans had guessed the same movement across the cut, to 0.3 m + 1 % of the way and 3 deg (with half of that a share of 0.6 is enough instead of 0.7), or
- three loops that tell the same story, two more than tell another one, after 10 m of way (4 m after a short lift).

Put down somewhere, or switched off in between, there is no guess: then only the second way is open.

A joining by the first way is provisional (`Mapper.sure`, three states: MAP.md) until a second look, only with what was seen after it, says the same; if that says something else the joining is taken back.

| what cuts | with what | on the real robot |
|---|---|---|
| no scan fits the map for 1 s | LiDAR | there |
| the scans pull the pose more than 0.8 m (0.5 m if meanwhile a tenth of a scan did not fit) or 10 deg away from IMU and wheels within 1 s | LiDAR, IMU, wheel angles | there |
| it moves while the wheels stand | LiDAR, IMU, wheel angles | there |
| it falls: less than 2.5 m/s2 felt over 0.12 s | IMU | there |
| within 1 s it goes 0.12 m more up or down than a slope of 0.35 gives for that way | LiDAR, IMU | there |
| `LIO.hands`: the wheels have carried nothing for 0.3 s | load of the wheels | **only if the low level works it out** (from torque and wheel speed); in the runs marked "told" the signal is taken from the simulation |

Known limit from tuning: a jump of 4 m that the IMU did not feel (time cut out of a recording, as if the robot had been switched off meanwhile) was not noticed. After switching on, the robot has to find its place anew.

**Count, fixed before any run.** Three drives with new seeds (bench 251, yard 252, blocks 253), 12 events: 3 times dropped from 0.2 m; 6 times carried 3, 5, 8, 15, 20 and 30 m, some set down turned; 3 times lifted, held for 3 s and put back on the same
spot turned. Each with the LiDAR open and covered: 24 cases without any word from the low level (run first), and the same 24 told. Marks: no false loop; cut within 1 s when told, within 3 s when not told and the LiDAR open; at most one false cut in
60 min of ordinary driving with kerbs, slabs and a cable bridge; after joining right to 0.5 m; a case that cannot be joined must say that it does not know where it is, and is counted by itself, not as a failure. Not told AND covered may fail; then it is
written down as a limit. A drive in which the robot gets stuck is noted and the next seed taken.

The 60 min are the seven drives and 113 (known) and one new drive with three pushes of 150 N for 0.2 s from the side. That was to be 254 (yard); it is spoilt: 10 s after the first push the robot fell at the loading ramp (x 57.95, y -31.3) and stayed
stuck until 113 s. The push has no part in it. The robot stops before the ramp, climbs it on purpose, slantwise, and tips over; so did 217 and 252 at the same place (traced by the control agent; every controller from c5 to c7 did it in this town, and c7
now climbs only where the planner allows the height). Seed 255 gave the same course. So 256 replaces it with another way, the round, which stays 17 m away from the ramp, and the pushes at 50, 80 and 262 s; at 80 s least is upright around the robot on level ground
(about 550 points of a scan within 12 m, 1400 elsewhere). Way and pushes were chosen before the recording, from older drives.

**The 24 cases, counted 23 Dec (version 2, frozen before; each run once)**

| 12 events each | cut after, at most | loops taken, false | knew its place again | by one loop, wrong | farthest off while it says it knows | did not find it, and said so |
|---|---|---|---|---|---|---|
| not told, LiDAR open | 0.8 s | 67, **0** | 8 | 5, 0 | 0.34 m | 4 |
| not told, LiDAR covered | 0.8 s | 25, **0** | 2 | 1, 0 | 0.34 m | 10 |
| told (signal taken from the simulation), open | 0.3 s | 72, **0** | 8 | 4, 0 | 0.26 m | 4 |
| told, covered | 0.3 s | 36, **0** | 2 | 1, 0 | 0.32 m | 10 |

- All marks for the cut and for false loops are met: 0 false of 200 loops in 12 runs, and of 270 pieces that passed the single test none was at a wrong place. Until the cut the pose was at most 0.05 m off. Every joining was right; the 11 by one loop were at most 0.08 m wrong.
- Finding its place again is the weak side. When it was found, LiDAR open: after 1.5, 1.7, 3.3, 4.5, 10, 10, 35 and 40 m (3 to 76 s) not told; 1.5 to 35 m told.
- Not found with the LiDAR open: 251 at 100 s (carried 8 m) and at 170 s (put back turned), 253 at 60 s (carried 30 m) and at 150 s (dropped), until the next event or the end, 31 to 79 m. In the first and the third the robot drove at most 1 m of the next 45 m within 3 m
  of ground it knew; in the other two it drove its first 10 m in a row over known ground just before the next event. So in none of the four was there much to find; in use the robot must turn back to known ground instead of driving on.
- LiDAR covered while carried: the place is found again in 2 of 12. No scan joins the two sides, and IMU and wheels alone lose metres to tens of metres in the hands, so there is no guess that could be a witness.
  In 4 of the 10 the robot later drove 10 m in a row over ground it knew and did not recognise it with three loops. Cause, looked into on 23 Dec after the count: **a fault in the rule that joins (`Slam.seek`, "JOIN - 1 more than tell another one")**.
  It counts every waiting loop that does not tell the same story as one that speaks against, also when the two lie more than 60 m of way apart or lead to different pieces of map and so cannot be compared at all. Right loops outvote each other that way: on 111 and 112, carried 15 m and noticed,
  18 and 20 loops waited, all right, none contradicting another, and the place was never found; in the 24 cases no waiting pair of the same two pieces contradicts either. The fault is on the safe side: a place missed, never a wrong one. Version 2 stays as it was counted; the cure (only a contradiction counts against) belongs to version 3.
- Cuts that belong to no event, the same in all four runs of a drive: 252 at 43 and 45 s, getting up from its fall at the loading ramp (38 s, leaning 83 deg; not one of the 12 events); 253 at 269 s, hanging with one wheel on a kerb for 5 s, leaning 10 deg, that wheel turning backwards while the robot moved.
- 251 to 253 were driven by the older controller (c5) in the town of commit 9ee9379.

**Ordinary driving with version 2 (drives known: version 1 was counted on them, and their results had been seen; none of the limits of version 2 comes from them).** Same recordings, same faults, not told anything.
| version 1 -> 2 | 112 round | 215 blocks | 116 bench | 213 back | 217 yard | 111 round | 114 both | 113 back |
|---|---|---|---|---|---|---|---|---|
| **false cuts** | 0 | 0 | 0 | 0 | 0 (a) | 0 | **1** (b) | 0 |
| drift over 10 m, rms, % | 0.46 -> 0.44 | 0.50 -> 0.42 | 0.50 -> 0.42 | 0.39 -> 0.37 | 0.57 -> 0.42 | 0.39 -> 0.38 | 0.44 -> 0.40 | 0.41 -> 0.40 |
| over 100 m, rms, % | 0.20 -> 0.20 | 0.25 -> 0.19 | 0.28 -> 0.21 | **0.22 -> 0.25** | 0.18 -> 0.13 | 0.18 -> 0.18 | 0.20 -> 0.18 | 0.18 -> 0.19 |
| over 100 m, 95 %, % | 0.44 -> 0.44 | 0.50 -> 0.44 | 0.53 -> 0.54 | **0.42 -> 0.54** | 0.31 -> 0.39 | 0.38 -> 0.42 | 0.40 -> 0.36 | 0.40 -> 0.45 |
| slip within 2 s, 99 % / largest, mm | 35 / 113 -> 28 / 46 | 89 / 175 -> 37 / 60 | 131 / 215 -> 29 / 43 | 36 / 70 -> 29 / 68 | 185 / 211 -> 38 / 53 | 40 / 129 -> 29 / 53 | 42 / 104 -> 30 / 71 | 36 / 80 -> 28 / 78 |
| places with more than 50 mm | 1 -> 0 | 6 -> 3 | 2 -> 0 | 3 -> 2 | 3 -> 2 | 2 -> 1 | 3 -> 1 | 2 -> 1 |
| version 2: off at the end, before -> after closing loops, m | 0.54 -> 0.02 | 0.37 -> 0.02 | 0.21 -> 0.08 | 0.34 -> 0.02 | 0.05 -> 0.03 | 0.39 -> 0.07 | 0.71 -> 0.02 | 0.06 -> 0.07 |
| version 2: false loops / taken | 0 / 20 | 0 / 25 | 0 / 20 | 0 / 19 | 0 / 12 | 0 / 16 | 0 / 80 | 0 / 15 |

One false cut in 64.6 min (3874 s, 2975 m; both versions scored here with the same function, `score.py calm`); the mark was at most one in 60 min. With the new drive 256: one in 72.2 min. The large slips (100 to 215 mm) of version 1 are gone in all eight drives; over 100 m version 2 is better in four, the same in two, and worse in 213 and a little in 113.
(a) Cuts at 50 and 54 s belong to its fall at the loading ramp. (b) 114 at 48 s, x 21, y -25: straight on at 1 m/s along a smooth street front, wheels right to the centimetre. The scans fitted well (95 %) and still pulled 0.9 m along the street within a second; the filter did not follow them, because it knew that a smooth
front says nothing along the street, but the test for the cut adds up the pull without asking that. The place was joined again after 295 m and 372 s, when the robot came back to ground it knew; until then it said that it does not know where it is. In use that means standing or turning back for nothing. Cure for a version 3: count
the pull only along directions that the scan fixes. The slips near x 25, y -26 lie in the same street.

**The new drive 256 (the round, 357 m, 455 s; pushes of 150 N at 50, 80 and 262 s; counted once, 23 Dec).** Drift 0.24 % over 100 m (95 %: 0.55 %); off at the end 0.49 -> 0.06 m; places passed twice 0.23 -> 0.02 m apart; 0 false of 22 loops; largest slip 93 mm within 2 s, during the third push.
Cuts: at 51 and 53 s after the first push (it moved while the wheels stood; place known again after 6.4 m, 7 s), none at the second push, at 264 to 268 s when the robot tumbled down a slope of 20 % after the third (known again after 60 m, 94 s). No cut without an event. While it says that it knows its place: at most 0.46 m off.
Version 2 in ordinary driving altogether: 0 false of 229 loops in 9 drives.

### Streets that look alike (version 2): the mark, no false loop, is MISSED
An artificial town of identical houses (`alike.py`), 6 towns (seeds 31 to 36), 0, 1 or 3 things (bins, bushes) per 10 m of street to tell them apart, odometry error 0.3 or 2 % of the way; each once as it is and once cut and carried 20 m after 330 m.
| | runs | loops taken | runs with a false one | |
|---|---|---|---|---|
| as it is | 36 | 547 | **4** (8 loops) | seed 31 with 3 things; seed 33 with 0, 1 and 3 things; all at 0.3 %. So 2 of 6 towns |
| cut, carried 20 m | 36 | 283 | 0 | but with 0 or 1 thing only 1 of 24 runs found its place again; with 3 things all 12, after 115 to 160 m |

It is always the same mistake: new ground that looks like known ground 12 m further on. The true place is not in the map, so nothing speaks against it; two loops 5 m apart agree; both are 12.0 m wrong, and until then the odometry was less than 1.1 m off. The robot is "sure" and 12 m wrong.
In two of the four runs right loops threw the false ones out after 50 and 55 m (once with a third loop, further back); in the other two they stayed, the robot's own place came back after 105 and 145 m, but the map stays bent by up to 6.4 m.
Cure, for version 3: the more a loop contradicts the odometry, the more it has to prove.

**How far the odometry can be trusted.** Not by the filter's own word: the 95 % radius from `LIO.sure` stays at 2 cm, because the map it is held against rolls along with the robot; it covers the true drift over 10 m in 77 to 82 %, over 100 m in 9 to 10 %, over 200 m in 1 to 2 % of all pieces. Nobody may use it as an error of the place.
Measured instead, 9 drives, version 2: over 100 m (5549 pieces) 95 % below 0.23 to 0.26 m, 99 % below 0.34 to 0.52 m, largest 0.75 m and 0.71 deg; over 200 m (3387 pieces) 0.39 to 0.49 m (95 %), largest 0.67 m and 0.95 deg.

### Made harder on purpose (version 2, the 8 known drives)
| off at the end, m, before -> after closing loops | 112 | 213 | 111 | 113 | 217 | 116 | 215 | 114 |
|---|---|---|---|---|---|---|---|---|
| odometry 1 % worse | 1.15 -> 0.05 | 0.84 -> 0.08 | 1.03 -> 0.07 | 0.76 -> 0.08 | 0.59 -> 0.06 | 1.29 -> 0.10 | 0.89 -> 0.06 | 2.03 -> 0.05 |
| 3 % worse | 2.76 -> 0.11 | 2.20 -> 0.21 | 2.75 -> 0.11 | 2.29 -> 0.15 | 1.70 -> 0.17 | 3.59 -> 0.14 | 2.27 -> 0.60 | 4.83 -> 0.10 |
| 3 % worse, other seed | 9.59 -> 0.06 | 8.60 -> 0.12 | 8.99 -> 0.03 | 8.84 -> 0.06 | 5.06 -> 0.05 | 8.99 -> 0.10 | 7.82 -> **1.34** | 7.07 -> 0.09 |
| carried 15 m, noticed: knew its place again after | never | 100 m | never | 100 m | never | 35 m | 80 m | 205 m |

- False loops: 0 of 614 with worse odometry (24 runs), 0 of 159 when carried and noticed (8 runs). **Carried 15 m and not noticed: 1 false of 97 (116)**, as in version 1; this is the case the cut exists for.
- Map cells more than 0.3 m off a true wall after closing: up to 0.8 % as it is, 1.2 to 6.0 % at 1 % worse, 18 to 39 % at 3 % worse: the parts passed only once stay bent.
- Carried and noticed, version 2 found its place in 5 of 8; version 1 in 6 of 7. That is a step back, by the fault in the rule that joins (above): more, shorter pieces after a cut outvote each other.

**20 s without any scan at 1 m/s** (112, 213, 215, 116; version 2): off at the end 0.49, 0.29, 0.34 and 0.21 m, no more than without the gap; 0 false of 82 loops. In 213 the first scans after the gap did not fit, the track was cut and joined again after 105 m, 169 s (at most 0.72 m off).

**Put down anywhere in a known map: how long until it is sure?** Map of 112, drives 111, 213 and 113, a start every 20 m, 54 starts (version 2): sure and right 53, sure and wrong **0**, not sure within 80 m 1. Median 10 m and 13 to 17 s; 90 % within 22 to 23 m and 33 to 49 s; longest 50 m, 67 s. Then 2 cm off (median), at most 10 cm.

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

### Tilt that turns with the robot (version 2, 9 known drives: the seven, 113 and 256)
Whoever lays scans into a map sees level ground at two heights under two headings if the LiDAR stands otherwise than believed: 1 deg is 10 cm at 6 m. The filter estimates the mounting (`LIO.C`) and gives it to autonomy (`mapper.Mounting`, MAP.md). Split per minute, deg, median / 95 % (two groups of drives):
| | turns with the robot | leans the whole map | rest, rms |
|---|---|---|---|
| points as the mounting is believed | 0.40 / 0.56 and 0.56 / 0.70 | 0.12 / 0.31, 0.11 / 0.17 | 0.25, 0.24 |
| points turned by `LIO.C` | **0.09 / 0.21 and 0.09 / 0.18** | 0.12 / 0.31, 0.10 / 0.20 | 0.25, 0.24 |

- Tilt of `LIO.C` still wrong: after half a turn on the spot at the start (213, 215, 217) 0.04 to 0.10 deg at 10 s, without the turn 0.08 to 0.53 deg at 10 s and 0.13 to 0.22 deg at 60 s. Right after the turn it is still 0.2 to 0.3 deg: it needs 6 s more. So half a turn belongs to the start of every drive.
- What is left differs between two headings more than 120 deg apart within a minute by 0.5 deg (median of the worst pairs), 0.75 to 1.0 deg (95 %); without `LIO.C` 1.0 to 1.3 and 1.6 deg.
- Height: off by 20 mm rms over 10 m of way, 41 to 44 mm over 30 m, 83 to 109 mm over 100 m, no preferred direction (mean -0.2 to -0.6 mm per metre). Back at the same place within 60 s (median 20 m of way): 9 to 15 mm median, 39 to 46 mm (95 %), at most 53 mm.
- **Assumed, not measured: the play of the mast**, 0.2 deg each way about both level axes. The value is the largest one the body agent gave from the tolerances (0.1 typical); that it jumps over when the push exceeds 0.3 m/s2 and then rings at 30 Hz is a guess of mine. The rest of 0.24 deg is put down to it. The error of the mounting itself, 0.3 deg about each axis, is assumed too.
  **To be measured first on the real robot:** the play at the LiDAR (push the mast's head by hand both ways, dial gauge, 0.2 deg are 1 mm at 290 mm), and the mounting angle after half a turn.
- `LIO.C` holds for the LiDAR only. The mounting of the depth cameras is estimated by nobody. A mast bent by a fall is not noticed.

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
- A copy of a street, with the real one never seen: version 2 took the copy (4 of 36 runs), version 3 did not in 36 new ones. After being carried it can still join at a wrong place in a town without anything to tell the houses apart (4 of 7 joinings there, above).
- LiDAR mounting: turns about the two level axes are found well, the turn about the vertical weakly; a shift is not estimated at all.
- No other town was tested: the same small quarter, never more than 20 m from the round.
- Run time on the robot's Orin NX: not measured, only estimated (version 3, above).
- After being carried or a fall with a cut it finds its place only after 10 m of driving or more over ground it knows, in 2 of 12 cases within the drive (version 3, above), and nobody drives it there: it stands and waits for a person.
- "Provisional" in a street of equal houses can be the wrong street, 30 m off (11 of 11 joinings after a wrong guess).
- Stuck with turning wheels it can lose the track although nobody touched it (drive 273).
