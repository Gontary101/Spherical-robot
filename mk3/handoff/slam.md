# Localisation and mapping (`mk3/slam/`)
## Now
(23 Dec, 15:12 UTC. Everything in simulation. All numbers with their conditions: `mk3/slam/README.md`, "Version 3".)
- **Version 3 is the code in `mk3/slam/`, frozen.** md5: slam 65a07ba1, lio c932facf, loops 506ea29e, faces b2b91f37, mapper a7eb53ea, odom c0b1afe7, data d6666d30. No version 4 is planned: what is not met stands below as a limit.
- **The map has three states, `sure`:** False (does not know where it is), "provisional" (three loops agree over 10 m of ground), True (four over 25 m, each to a place that is there only once on all the ground known). Agreed with autonomy: *a provisional map may be used to drive locally, never to announce "arrived" at a place of the old map.* The autonomy code in the tree (37b8935d plus a line for recordings) does not keep the second half yet: `stack.py` says "arrived" without asking `sure`. Their next version (e22e7269 or c150fe45, decided by 16:00 UTC) stands and says "unsure".
- **FIRM MARK, never "sure" at a wrong place:** HELD in the last count: 0 times in 215 tries with a wrong guess made on purpose, new streets that look alike (seeds 51 to 56), once. Only 11 of those tries joined at all, so 0 of 11 still allows up to about 1 in 4.
- While "provisional" it can be wrong by a whole street where houses are alike: all 11 joinings of those 215 tries were 30 m wrong (0 things per 10 m of street: 8 of 120; 1 thing: 3 of 65; 3 things: 0 of 30), and stayed "provisional". Carried 20 m and noticed, it found its place with 3 things per 10 m in 18 of 18 runs, with 0 or 1 thing in 0 of 26, and said so. In ordinary streets 492 wrong guesses: 190 joined, none wrong.
- The rule behind it (`Slam._lone`) came last, at 13:42 UTC: before it 4 of 4 wrong joinings became "sure", 30 m wrong. In ordinary streets it costs nothing: 8 of 8 tries became sure, 7 at the same metre as before, 1 after 55 instead of 50 m; from provisional to sure 20 to 45 m of driving.
- The 72 runs in the towns 41 to 46 (1605 loops, 1 false: 0.63 m along a smooth street, not a wrong house) were counted before that rule. 6 of them again: the same to the last bit up to "provisional", 5 of 6 to the end.
- New drives in the old town, once, never looked at before: ordinary 271 to 274 (30 min, 1.4 km): drift 0.20 to 0.23 % over 100 m, 0.07 m off at the end of all four, 0 false of 78 loops, **one false cut** (273, stuck with turning wheels; found again after 10 m). With hands 261 to 263: 0 false of 84 loops, every one of 12 events noticed within 0.8 s, but **its place found again in only 2 of 12** (version 2: 8 of 12 with the LiDAR open, on other drives). That is the price of never trusting one loop alone.
- **After being carried it stands and waits for a person; it does not search by itself.** Slam needs at least 10 m of driving over ground it has seen before it can say "provisional" (measured: 10 to 125 m), and autonomy stands while `sure` is False. A search drive is not built on either side.
  What a person has to do: DRIVE it by hand control about 10 m, better 35 m, over streets it already knows, until `sure` is True. Do not carry it: that cuts the track again. Never tried with a person or a hand control, and there is no way yet to tell it the place.
- Time per scan, one thread: 21.9 ms median, 34.8 ms (99 %) on an EPYC 7B13 with other jobs beside it, an upper limit. Orin NX: estimated 31 to 53 ms and 49 to 84 ms, NOT measured.
- Mounting of the LiDAR: `mount`, `mount_ok` in `MAP.md`. Every drive should begin with half a turn on the spot and 6 s more. **The play of the mast (0.2 deg each way) is assumed: first thing to measure on the real robot** (README, "Tilt that turns with the robot").
- `LIO.sure` is NOT how far the place is off. Use `slam.LIKELY`: 1 m + 1 % of the way, 4 deg + 0.3 deg per root metre.
- **Together with autonomy:** `mk3/slam/joint.sh round wrong full` (its head says what each run asks). My two runs with 37b8935d were cut off when the machine was lost (after 320 and 261 s of the mission, nothing evaluated): the stand at (31.2, -22.2) did not come back in the first. **No joint run with version 3 has been seen to the end.** Autonomy runs them with its frozen version in the tree, one line: `bash mk3/slam/joint.sh round wrong full` (one core each; results in `mk3/slam/run/joint/*.txt`, the last line is the summary).
- Next, for whoever goes on: the joint runs with the frozen navigation; the search drive; a time per scan on the Orin itself; the mast's play.
- Seeds used up: 0, 31 to 36, 41 to 46, 51 to 56 (streets that look alike), 101 to 104, 111 to 117, 120 to 122, 131, 142, 143, 151, 153, 154, 213 to 217, 251 to 256, 261 to 263, 271 to 274. All drives belong to the old town (fingerprint 4b6fca2ecd38, commit 9ee9379); it changed on 23 Dec at 10:59 UTC.
- Kept, scratch folder `slam/keep/`: `v3/` (the seven new drives, their loops and scores, keyframes and map of 271, all count files, my scripts), `keep2.tar` and `k24/` (older drives); town of those drives: commit 9ee9379. Scans are not kept, `cast.py` makes them again.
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
With only a copy of a street in the map (never seen the real one) it can join at the copy; since version 3 that stays "provisional" while the copy is there more than once. Vibration of the body (1 m/s2 rms while it drives), glass, mixed points and mounting errors are assumed, not measured. At standstill the full-physics simulation shows 0.017 m/s2 rms, the sensor's own noise and nothing else. One small town quarter; no other town. Run time on the robot's computer is not measured, only estimated.

**Of the container this was written in** (not needed): recordings on the rented machines in `/content/w/slam` (cad) and `/content/w/slama` (both), helper scripts and results in `/tmp/claude-0/s/525340786753/scratchpad/slam/`. Drives 111 to 117 and 120
exist only there; the same seeds make them again if the town is the same (`meta.json` of a drive names it, now 4b6fca2ecd38).
