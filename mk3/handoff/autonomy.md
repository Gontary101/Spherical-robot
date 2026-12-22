# Autonomy (mk3/autonomy/): perception, map, planner, missions

## Now
22 Dec 22:00 UTC. Nothing is frozen; the final benchmark has not been run. All results below are with the old controller snapshot c5 (tools/c5).
- Decided: no kerb above 50 mm (`planner.Caps.kerb_mm`, env GYRA_KERB_MM) until control has proven more. No mission needs one: all keep their ways and times at 50 mm; at 0 only daily_round gets longer (cable bridge of 45 mm in the passage).
- Works, fast (kinematic) simulation: night_watch 106 to 117 s, first_aid 54 s, no_stairs 53 to 90 s, time_trial 276 s (was 417; the bridge is solved). Drops with a pose that slides as the SLAM filter's does: 0 of 36 over the edge.
- Works, full physics: 1 m and 150 mm drops 30 runs each, no foot or tyre over the edge (older code, reserve 0.24 m).
- New this evening: half a turn on the spot before the map begins; every full-physics mission writes `loads` and `passed` (383/515 N on a tip, 90 N sideways, 600/820 N on an edge); front foot stops 0.10 m before unseen ground; a rim turned away from is given 0.15 m more, after three turns it is closed for a minute; the way chosen last is 20 % cheaper (against going to and fro).
- Running: all seven missions, kinematic, at 50 mm; drop block seed 72.
- Open: follow_me loses the person (13 to 15 % of the time right); daily_round went to and fro at (6, 20) after lane_west for minutes; turning on flat ground already takes 83 of 90 N sideways (told to control).
- Next: 1. those two; 2. all seven kinematic in one table; 3. daily_round in full physics with c6, state every 10 s, then film recordings from those states; 4. the other six; 5. drops 30 + 30 counted; 6. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (not released yet) for steps 3 to 6.
- Go on with: `cd mk3/autonomy && GYRA_MK3_SNAPSHOT=$PWD/tools/c5 python play.py follow_me` (kinematic, prints every decision; 5 to 15 min)

## What the next owner must know
- Files: perception.py (elevation map, fine map, tracker), planner.py (Terrain; GlobalPlanner = far + near field; Atlas = whole given map), local_planner.py + fast.py (MPPI, numba), stack.py (behaviour, 10 Hz), mission.py (orders), play.py (missions in the quarter), bench.py (Mk2's 13 scenarios plus kerbs, slopes, rubble, crowd), simworld.py (simulated sensors, odometry; `KinSim` = no forces).
- Controller: always set `GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c5`; mk3/control is work in progress until "c6" is announced.
- `play.py <mission> [--full] [--until s] [--keep folder] [--go-on file] [--rec file]`. `--keep` writes the whole state every 10 s (needs `pip install cloudpickle`), `--go-on` drives on from one; identical in the kinematic simulation, not checked in full physics. Full physics runs about 20 times slower than real time on a loaded core.
- `test_mission.py` (patrol, follow, turn, cross, closed, battery, fall; kinematic) takes 11 min on a loaded machine (4 min of CPU); one name at a time is quicker: `python test_mission.py patrol`.
- Tools: quick.py (regression), drop.py (approaches to drops), edgetest.py, adversary.py (tries to drive it over edges), stairmap.py and rimbias.py (how exactly the map shows stairs and rims), stoptest.py, playdbg.py (mission with pictures), mk2.sh (Mk2 on the same seeds).
- One rule for drops, in stack._feet and local_planner.View: distance to the rim as freshly seen, minus 0.20 m, minus what the odometry may have slipped since; speed so that it stops within that.
- Slope rules (planner.Caps.ramp_rules, off with GYRA_NORULES=1): across at most 5 deg, along at most 12, no turning above 5, no waiting on slopes near people. 12 and 20 deg benchmark worlds are therefore "closed by the safety rule"; `bench.py --norules` gives the ability, not allowed in use.
- Seeds: tuned on 500, 700, 100. Block 7000 is for the one final run and has never been looked at.
- Not protected or not true to life: steps that no sensor has seen (only driven slowly); GLASS IS SOLID for the simulated LiDAR and cameras; wet ground and glare are not simulated; 150 mm drops are a real risk (an older version fell there, 34 deg); ground seen through a steel grating is taken for the ground (cure: two grounds per map cell, chosen by the height the robot stands on).
- Odometry in the missions is an error model measured from mk3/slam's filter, not the filter itself; own scan matching (match.py) is used only when the LiDAR odometry is lost. slam hands maps over by `Autonomy.new_map(prior, p2m, number, sure)` (written, not tested). Objects from recognition: `p["objects"]`, only ever adds caution.
