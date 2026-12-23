# Localisation and mapping (`mk3/slam/`)
## Now
(23 Dec, 08:18 UTC. Everything in simulation. All numbers with their conditions: `mk3/slam/README.md`.)
- TWO VERSIONS of the filter. Version 1 (commit d648a4a) is what the seven counted drives (111, 112, 114, 116, 213, 215, 217) say: drift over 100 m 0.18 to 0.29 %, end 0.11 to 0.72 m, with loops closed 0.02 to 0.12 m, false loops 0 of 785 in 28 runs (counted 22 and 23 Dec).
  Version 2 = version 1 + the cut (`LIO.cut`) + two faces per cell (`faces.py`) + faster registration of loops + joining after a cut (`Slam._witness`). FROZEN 23 Dec 06:05 and counted: lio 8b6e6002, odom c0b1afe7, slam 8ceac4da, loops 0e8715e4, faces 062baa57 (md5).
  What COUNTS for version 2: 251 (bench), 252 (yard), 253 (blocks), 256. The seven drives and 113 ran again with it, "drives known". Tuning drives: 151, 153, 154. Change nothing in these five files before 256 is through.
- **Version 2 is accepted (coordinator, 23 Dec): the film and the missions use it.** In all counted drives through the town it never took a wrong place for the right one: 0 of 407 loops in 20 runs (200 with hands on the robot, 207 in ordinary driving).
- **MARK MISSED in the artificial town of identical houses** (`alike.py`, seed 31, 3 things per 10 m): two loops, both 12.0 m wrong, were taken at way 405 m; right loops threw them out again 55 m later. 1 of 38 runs so far, 19 of them with a cut (seeds 32, 33 and 36 still running). Cause: new ground that looks like known ground 12 m further on; the search reaches 1.5 m + 5 % of the way.
- **After being carried with the LiDAR covered it found its place in 2 of 12 cases within the drive, otherwise it says that it does not know.** With the LiDAR open: 8 of 12. While it says that it knows its place it was at most 0.34 m off (24 cases).
- One false cut in 65 min of ordinary driving: 114 at 48 s, a smooth street front (x 21, y -25), the scans pull along the street and the wheels are right; joined again after 295 m. 254 and 255 are spoilt (fell while climbing the loading ramp at x 57.95, y -31.3); 256 (the round, three pushes) still to come.
- VERSION 3, one package, begun only after what is queued below: (0) a loop that moves the robot further than 1 m + 1 % of the way needs four loops that agree over 25 m of way (proposal, asked), (1) time per scan if it does not fit, (2) the false cut: a direction in which the scan knows little must not outvote wheels and IMU, (3) known ground not recognised after a cut: cause found, waiting loops that cannot be compared count against each other in `Slam.seek` (`rest`); only a contradiction may count; the limit 0.78 stays. Tuned on 151, 153, 154, 113, 114 only.
  Counted on new drives, seeds chosen now: with hands 261 (bench), 262 (blocks), 263 (back); ordinary 271 (round), 272 (facades), 273 (blocks), 274 (back).
- Mapper and autonomy together (`slam/together.py`): 60 s kinematic without a map: 0 touches, at most 0.23 m off. The whole round (seed 1, autonomy of commit f2cc660) stood still for good at (31.2, -22.2) after 82 s, open ground in truth; being repeated with autonomy as committed now, the stand is kept for `tools/standview.py`.
- Next: look-alike streets (seeds 31 to 36, in the queue); 20 s blind; metres and seconds until it has found itself in a known map (tuning with the older joining: 10 to 80 m, a few not within 80 m); time per scan on a quiet machine (10 Hz on the robot's computer is not shown).
- Recordings, keyframes and results that cannot be made again quickly: scratch folder `slam/keep/keep1.tar`; the town they belong to (fingerprint 4b6fca2ecd38) is commit 9ee9379.
- Blocked by: nothing.
- Go on with: `bash mk3/slam/run.sh round 201` (whole chain on one machine, hours on 2 cores; seeds used up: 0, 101 to 104, 111 to 117, 120 to 122, 131, 142, 143, 151, 153, 154, 213 to 217, 251 to 256).

## What the next owner must know
**From a clone.** `mk3/requirements.txt` is enough (checked in a new environment with its numpy, scipy, numba, mujoco, small_gicp and gtsam). `run.sh` says at its head what it can do; its steps are:
```bash
python mk3/slam/test_slam.py                                  # two checks without data; with the folder of a drive four
python mk3/slam/drives.py round run/drives/round_1.npz 1200 1 # the drive in full physics, seed 1 (routes: round back both blocks bench yard facades)
python mk3/slam/cast.py run/drives/round_1.npz run/data/round_1 --cores 4 --seed 1 --glass --mixed      # scans, IMU; about 2 GB
python mk3/slam/cast.py wheels run/drives/round_1.npz run/data/round_1                                    # wheel angles
python mk3/slam/odom.py run/data/round_1 run/out/k.npz --method lio kf=0.4 lag=0.005 turn=0.3 shift=0.005 gain=0.005 mast=0.2 height=0.0005 shake=1 tread=0.01 --fault-seed 1
python mk3/slam/slam.py run/out/k.npz run/out/own.npz         # loop closure; worse=0.01 seed=1, cut=100 carry=15 known=1: made harder on purpose
python mk3/slam/score.py table run/data/round_1 run/out/k.npz # tilt, drift; also: slips holds loops walls decoys reloc
```
`mkdir -p run/drives run/data run/out` first, or let `run.sh` do it (it writes to `mk3/slam/run`, not in git; `DIR=` for another place). A short try of the whole chain, 2 core minutes: `UNTIL=40 CUT=10 bash mk3/slam/run.sh round 900`.

As the robot is to be used, with half a turn at the start: `STILL=8 SPIN=180 MORE=still=0 bash mk3/slam/run.sh round 201`.

**Decided, do not begin again.** Own filter (`lio.py`) on small_gicp. RKO-LIO (1.1 to 3.0 % over 100 m, map leaning up to 11 deg) and KISS-ICP (fails) are comparison lines only; cause not found.
The odometry frame is never corrected; corrections go into goals and the global map only (`MAP.md`, agreed with autonomy). No GPL or AGPL code. A false loop is worse than a missed one: the limit is zero.

**Rules of the proof.** Only `score.py` opens the truth. Thresholds are chosen on tuning drives; test drives are run once. Every number with its conditions; `README.md` holds the tables.

**What cost time.**
- `cut=`/`carry=` in `slam.py` (carried on purpose) tilted the whole odometry when the robot stood on a slope at the cut, 13 deg in run 116: impossible in reality, the filter knows the vertical. All 8 loops found were right, but they could not be
  balanced and were thrown out. Put right in the repository on 22 Dec, 22:50; the counted runs go on with the old set-up as frozen, the carried cases are to be repeated separately. With the vertical right the same loops balance to 3 cm (recalculated).
- The false loop of "not noticed": a piece of 10 m that lies half before and half after the jump. The filter itself should notice a jump (a scan does not fit for a second, a new map begins); `snatch=15 at=150` in `odom.py` tests that, not run yet.
- The tilt must be scored without aligning the start: an aligned score hid a map that leaned by 14 deg.
- The length of gravity must be fixed; as a free state it swallows the offset of the accelerometer.
- A map kept for the whole drive pulls the pose over by 0.1 to 0.2 m when an old place comes back into sight: the filter keeps only the last 15 to 30 m.
- After a gap without sight the old map may no longer overlap: after 1 s without a fit a new map begins, and `slam.py` treats it as a gap.
- Wheel readings refused for ever make a blind filter run away: after 5 refusals they are let in weakly.
- Two loops may only vouch for each other when they are neighbours (within 60 m of way); over a long way the odometry forgives too much and one false loop came in that way (thrown out again later).
- `side=0 blind=999` in `odom.py` is totally blind, not "nothing missing".

**"I do not know where I am": the fields to stop on.** `LIO.lost()` (10 Hz, in `lio.py`): no scan has fitted for 0.3 s, or it is in somebody's hands or falling. `Mapper.sure` (`mapper.py`): False from the moment the track was cut
until its pieces are joined again; as long as it is False, `Mapper.p2m()` is None, so there is no pose in the map. After switching on in a known map the same field is False until `reloc.py` has found the place. In recorded runs: `lost` in the
output of odom.py, `sure` (one per keyframe) in that of slam.py.

**Known limits.** A jump with nothing felt by the IMU (4 m, as if time had stood still) is not noticed by the filter. With the power on it cannot happen; after switching on the robot must find its place in the map (`reloc.py`) before it trusts its pose.
With only a copy of a street in the map (never seen the real one) it takes the copy; only the odometry can speak against it. Vibration of the body (1 m/s2 rms while it drives), glass, mixed points and mounting errors are assumed, not measured. At standstill the full-physics simulation shows 0.017 m/s2 rms, the sensor's own noise and nothing else. One small town quarter; no other town. Run time on the robot's computer is not measured.

**Of the container this was written in** (not needed): recordings on the rented machines in `/content/w/slam` (cad) and `/content/w/slama` (both), helper scripts and results in `/tmp/claude-0/s/525340786753/scratchpad/slam/`. Drives 111 to 117 and 120
exist only there; the same seeds make them again if the town is the same (`meta.json` of a drive names it, now 4b6fca2ecd38).
