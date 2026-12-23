# Autonomy (mk3/autonomy/): perception, map, planner, missions

## Now
23 Dec 01:05 UTC. Nothing is frozen; the final benchmark has not been run. ALL mission runs so far only served to find faults: they were driven without the gate below.
- THE GATE (`stack.Autonomy._gate`, `fast.apart`): last step before the controller for every command of every behaviour; can only slow down, stop or refuse. People: along the ways of robot and person over 2 s (person walking on, standing, stopping short) 0.45 m of air above 0.3 m/s, 0.25 m at any speed, nearer only what moves away. Walls: stopping must end before them. Cause: on 22 Dec "making room" drove into a person who came nearer.
- Its test: `python tools/peopletest.py 200` (every behaviour, people at 0.5 / 0.9 / 1.5 m, 25 min on two cores). Mark: 0 cases in which the robot's own motion takes air away below 0.25 m. First run is going.
- The test found a second fault: somebody who comes slowly (under 0.7 m/s) straight at the standing robot was not seen as a person at all (`Tracker._suspect` asked for the place they left to be seen empty; it lies behind them). Cured.
- `tools/gatecost.py`: what the gate costs in time, same episodes with and without.
- People who walked and now stand stay people (`Tracker.stood`); somebody who never moved in sight is a post to the LiDAR: only mk3/recognition can name them.
- New since yesterday: the cable bridge is ground with a speed limit, not an edge; gaps measured on the 5 cm grid; a thing seen well is not erased by single rays (chairs of the cafe); follow_me goes behind the person on their own way.
- Next: 1. the 200 cases; 2. all seven missions kinematic in one table; 3. daily_round in full physics with c6; 4. the other six; 5. drops 30 + 30 counted; 6. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (candidate tools/c6rc3, being counted) for steps 3 to 6.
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
