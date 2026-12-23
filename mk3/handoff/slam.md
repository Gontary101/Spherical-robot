# Localisation and mapping (`mk3/slam/`)
## Now
(23 Dec, 10:15 UTC. Everything in simulation. All numbers with their conditions: `mk3/slam/README.md`.)
- **Version 2 is accepted (coordinator, 23 Dec): the film and the missions use it.** FROZEN and counted (md5: lio 8b6e6002, odom c0b1afe7, slam 8ceac4da, loops 0e8715e4, faces 062baa57); do not change these five files in `mk3/slam/` before version 3 is accepted. Version 1 (commit d648a4a) is what the table "Counted test drives" says.
- What counts for version 2: 251 (bench), 252 (yard), 253 (blocks), 256 (round); the seven drives and 113 ran again with it, "drives known". Drift over 100 m 0.13 to 0.25 %, end 0.05 to 0.71 m, with loops closed 0.02 to 0.08 m. In the drives through the town never a wrong place for the right one: 0 false of 429 loops in 21 runs.
- **MARK MISSED in an artificial town of identical houses** (`alike.py`, seeds 31 to 36): false loops in 4 of 36 runs (2 of 6 towns), 12 m wrong while it said "sure". In two runs it threw them out after 50 to 55 m; in the other two the map stayed bent. With a cut: 0 of 36, but 23 of 36 did not find their place again.
- **After being carried with the LiDAR covered it found its place in 2 of 12 cases within the drive, otherwise it says that it does not know.** With the LiDAR open: 8 of 12. While it says that it knows its place it was at most 0.46 m off (24 cases and 256). Carried 15 m and NOT noticed (the cut switched off): 1 false of 97 loops.
- One false cut in 72 min of ordinary driving: 114 at 48 s, a smooth street front (x 21, y -25). After 20 s blind one more, when sight came back (213).
- Put down anywhere in a known map: sure and right in 53 of 54 starts, never wrong, median 10 m and 13 to 17 s of driving.
- `LIO.sure` is NOT how far the place is off (95 % radius 2 cm, covers 9 to 10 % of the true drift over 100 m). Use `slam.LIKELY` of version 3: 1 m + 1 % of the way, 4 deg + 0.3 deg per root metre.
- **Mounting of the LiDAR** (new, agreed with autonomy, not yet run together): `mount`, `mount_ok` in `MAP.md`, from `mapper.Mounting`. Every drive should begin with half a turn on the spot and 6 s more; then the tilt is known to 0.04 to 0.10 deg. The play of the mast (0.2 deg each way) is assumed, nobody has measured it: first thing to measure on the real robot (README, "Tilt that turns with the robot").
- VERSION 3 is being built in the scratch folder `slam/v3/` (constants and rules in `slam.py`): (1) a loop that moves the robot further than LIKELY needs four that agree over 25 m of way; (2) only a real contradiction counts against; after a cut three loops over 10 m give "provisional", four over 25 m "sure"; (3) the false cut: a direction in which the scan knows little must not outvote wheels and IMU; (4) faster filter, same poses to 1e-14 m.
  So far in tuning on look-alike streets: 0 false loops, also in the four runs that version 2 got wrong; robots carried in towns with 0 or 1 thing per frontage still do not find their place. NOT yet shown: the 492 wrong guesses (a first run joined nothing, so it proves nothing). Tuned on 151, 153, 154, 113, 114 and look-alike 31 to 36. Counted on new ones, chosen beforehand: with hands 261 (bench), 262 (blocks), 263 (back); ordinary 271 (round), 272 (facades), 273 (blocks), 274 (back); look-alike 41 to 46. Before that: `stress.py` (492 tries with wrong guesses) again with 0 wrong.
- Next: time per scan on a quiet machine; the round together with autonomy cc95b16d (`together.py`; before, one run stood still for good at (31.2, -22.2) after 82 s), with a loop 12 m wrong put in by hand (`--wrong 100,12,55`), and with the filter in full physics.
- Recordings, keyframes and results that cannot be made again quickly: scratch folder `slam/keep/keep2.tar` (drives, IMU, wheels, truth, logs and loops of the seven counted drives; their scans and keyframes were deleted for space: `cast.py` and `odom.py` make them again) and `env/kept/slam/` (251 to 253, 256); the town they belong to (fingerprint 4b6fca2ecd38) is commit 9ee9379. Seeds used up: 0, 31 to 36, 101 to 104, 111 to 117, 120 to 122, 131, 142, 143, 151, 153, 154, 213 to 217, 251 to 256.
- The town changed at 10:59 UTC (shapes f14735758857 / 034d62609b4b, 740 instead of 276). All numbers up to here and the new drives of version 3 belong to the old one (fingerprint 4b6fca2ecd38): a map or scan of the old town does not fit the new one at doorsteps, plinths, benches and covered cars. The rounds together with autonomy take the new one.
- Blocked by: nothing.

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
