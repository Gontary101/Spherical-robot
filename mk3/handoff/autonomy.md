# Autonomy (mk3/autonomy/): perception, map, planner, missions

## Now
22 Dec 23:10 UTC. Nothing is frozen; the final benchmark has not been run. All results below are with the old controller snapshot c5 (tools/c5).
- Limit for edges: 35 mm (`planner.Caps.kerb_mm`, env GYRA_KERB_MM; what the wheels roll over). The cable bridge (45 mm) is crossed as a small ramp that the given map marks by rule; `Caps.ramp_mm = 0` closes it (daily_round 285 instead of 202 s of way).
- New, not yet proven: one height per edge from all looks, decided with 95 % at 35 / 30 mm (`Terrain._judge`); people standing are a price, not a wall; places where it did not fit are looked at again after 120 s; c6's turning limits.
- VOID, to be run again: everything on slopes with code of 22 Dec 15:11 to 23:00 UTC (list below under "Void").
- Last times, kinematic, before these changes: night_watch 106 to 117 s, first_aid 54, no_stairs 49 to 90, time_trial 276 to 282, lost_ball finished; daily_round 17 of 20 steps, follow_me lost the person.
- Drops, kinematic, with a sliding pose: 0 of 36 over the edge (seed 72), nearest front foot 0.22 m (1 m deep) and 0.37 m (150 mm).
- Waiting for free machines: all seven missions kinematic, drop block seed 72 with the new code; then a new tuning seed (73).
- Next: 1. table of the seven; 2. daily_round in full physics with c6, state every 10 s, then film recordings from those states; 3. the other six; 4. drops 30 + 30 counted; 5. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (being counted, not released) for steps 2 to 5.
- Go on with: `cd mk3/autonomy && GYRA_MK3_SNAPSHOT=$PWD/tools/c5 python play.py follow_me` (kinematic, prints every decision; 5 to 15 min)

## Void
`fast.rollout` (what the local planner predicts for each candidate) overwrote its own variable `up` (how fast the speed may grow) as soon as one candidate touched ground steeper than 5 deg; all candidates after it were priced with a wrong acceleration, off by up to hundreds of seconds.
In the code between commits b559175 (15:11, still right) and 4b206bb (23:03, right again). Void are therefore the results of 22 Dec in that time that lead over sloping ground:
- the 8 deg ramp to the terrace and the terrace (daily_round, lost_ball, no_stairs by the ramp), the bridge in the park and the hill (daily_round, time_trial), the passage (daily_round, time_trial, night_watch), all mission times and ramp numbers (`ramp`: over5, askew, turned) from those runs;
- the slope worlds of 8, 12 and 20 deg, with and without rules. Not touched: drops, kerbs, crowds and Mk2's other worlds on level ground.
The test that finds it: `python tools/ordertest.py`: the same candidates in another order, and one by one, must give the same prices to the last digit. PASS now; the old code fails it in 19 of 20 cases. Run it after every change in fast.py.

## What the next owner must know
- Files: perception.py (elevation map, fine map, tracker), planner.py (Terrain; GlobalPlanner = far + near field; Atlas = whole given map), local_planner.py + fast.py (MPPI, numba), stack.py (behaviour, 10 Hz), mission.py (orders), play.py (missions in the quarter), bench.py (Mk2's 13 scenarios plus kerbs, slopes, rubble, crowd), simworld.py (simulated sensors, odometry; `KinSim` = no forces).
- Controller: always set `GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c5`; mk3/control is work in progress until "c6" is announced.
- `play.py <mission> [--full] [--until s] [--keep folder] [--go-on file] [--rec file]`. `--keep` writes the whole state every 10 s (needs `pip install cloudpickle`), `--go-on` drives on from one; identical in the kinematic simulation, not checked in full physics. Full physics runs about 20 times slower than real time on a loaded core.
- `test_mission.py` (patrol, follow, turn, cross, closed, battery, fall; kinematic) takes 11 min on a loaded machine (4 min of CPU); one name at a time is quicker: `python test_mission.py patrol`.
- How well the map knows an edge: table in mk3/README.md, measured with tools/edgelook.py. A drop never waits for the 95 %: over 60 mm down, or no ground seen, closes at once.
- Tools: ordertest.py (after every change in fast.py), quick.py (regression), drop.py (approaches to drops), edgetest.py, adversary.py (tries to drive it over edges), stairmap.py and rimbias.py (how exactly the map shows stairs and rims), stoptest.py, playdbg.py (mission with pictures), mk2.sh (Mk2 on the same seeds).
- One rule for drops, in stack._feet and local_planner.View: distance to the rim as freshly seen, minus 0.20 m, minus what the odometry may have slipped since; speed so that it stops within that.
- Slope rules (planner.Caps.ramp_rules, off with GYRA_NORULES=1): across at most 5 deg, along at most 12, no turning above 5, no waiting on slopes near people. 12 and 20 deg benchmark worlds are therefore "closed by the safety rule"; `bench.py --norules` gives the ability, not allowed in use.
- Seeds: tuned on 500, 700, 100. Block 7000 is for the one final run and has never been looked at.
- Not protected or not true to life: steps that no sensor has seen (only driven slowly); GLASS IS SOLID for the simulated LiDAR and cameras; wet ground and glare are not simulated; 150 mm drops are a real risk (an older version fell there, 34 deg); ground seen through a steel grating is taken for the ground (cure: two grounds per map cell, chosen by the height the robot stands on).
- Odometry in the missions is an error model measured from mk3/slam's filter, not the filter itself; own scan matching (match.py) is used only when the LiDAR odometry is lost. slam hands maps over by `Autonomy.new_map(prior, p2m, number, sure)` (written, not tested). Objects from recognition: `p["objects"]`, only ever adds caution.
