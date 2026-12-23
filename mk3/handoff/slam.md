# Localisation and mapping (`mk3/slam/`)
## Now
(23 Dec, 04:25 UTC. Everything in simulation. All numbers with their conditions: `mk3/slam/README.md`.)
- TWO VERSIONS of the filter. Version 1 (commit d648a4a) is what the seven counted drives (111, 112, 114, 116, 213, 215, 217) say: drift over 100 m 0.18 to 0.29 %, end 0.11 to 0.56 m, with loops closed 0.02 to 0.12 m, false loops 0 of 472 in 24 runs
  (without 114: its odometry is through, 0.20 % over 718 m, its loops are being worked out). Version 2 = version 1 + the cut (`LIO.cut`) + two faces per cell (`faces.py`) + a faster registration of loops. It is not frozen yet.
  The same seven drives will be run with version 2 beside version 1, marked "drives known"; the figures that COUNT for version 2 come from 251 (bench), 252 (yard), 253 (blocks), 254, looked at only after the freeze. Tuning drives of version 2: 151, 153, 154.
- Why `faces.py`: coming through a gate the robot sees the far side of a wall it knows from the near side; version 1 took one for the other and was pulled over by the wall's thickness, 15 to 20 cm in 2 s (seen in 154; at that place 15.9 -> 2.3 cm).
- Known fault of version 1: carried 15 m WITHOUT noticing gave 1 false loop in 6 drives. That is what the cut is for, see "Fields to stop on".
- Running: joining after a cut and version 2 against version 1 on 151, 153, 154; finding itself in a known map (tuning so far: pieces of 10 m 36 sure and right, 0 sure and wrong, 28 not sure; one scan standing still 78 / 2 / 50, so one scan is not enough).
- Next: freeze; the 24 cases and the 60 min (marks in the README, written before the first run); 251 to 254; look-alike streets; 20 s blind; metres and seconds until it has found itself; run time on a quiet machine.
- Recordings, keyframes and results that cannot be made again quickly: scratch folder `slam/keep/keep1.tar`; the town they belong to (fingerprint 4b6fca2ecd38) is commit 9ee9379.
- Blocked by: nothing. `nav.new_map` and `learn` on autonomy's side are not there yet (agreed in `slam/MAP.md`).
- Go on with: `bash mk3/slam/run.sh round 201` (whole chain on one machine, hours on 2 cores; seeds used up: 0, 101 to 104, 111 to 117, 120 to 122, 131, 142, 143, 151, 153, 154, 213 to 217; 251 to 254 are kept for the test).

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
