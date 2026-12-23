# Autonomy (mk3/autonomy/): perception, map, planner, missions

## Now
23 Dec 03:45 UTC. Nothing is frozen; the final benchmark has not been run. Mission runs before the gate (22 Dec) only served to find faults.
- GATE (`stack.Autonomy._gate`, `fast.apart`, last step before the controller, can only slow down, stop or refuse): 200 people cases (`tools/peopletest.py`), 0 in which the robot's own motion took air away below 0.25 m, 0 touched. What it costs in time: `tools/gatecost.py`, +1.1 s per episode with 6 pedestrians.
- "GROUND IS MISSING" and "NOTHING IS KNOWN" are two things now (next section). Sensor-fault worlds, seed 500, kinematic: 16 of 16 arrive (before: 6); drops with the same code: nothing over the edge, but the foot came to 0.11 m of a 1 m drop in 2 of 6 (wanted 0.20). Being repeated.
- Circling in daily_round (19 min) cured: traces of people who had long gone stayed closed at the border of the window (`Terrain.update`, `gone`).
- Planning limits: 1.5 rad/s, 0.30 m/s over 20 mm steps, 0.3 m/s on rough paving; stairs closed.
- LOST: `p["lost"]` (slam LIO.lost) or `new_map(..., sure=False)`: it stands, keeps nothing of the old place, plans anew when told where it is. `tools/carrytest.py` (carried 5 m, set down turned): 4 of 4.
- Next: 1. sensor faults and drops together until the marks hold; 2. all seven missions kinematic in one table; 3. with controller c6: daily_round in full physics, the other six; 4. drops counted (60 or more per height); 5. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (candidate `tools/c6rc3`, not released) for steps 3 to 5.
- Go on with: `cd mk3/autonomy/tools && GYRA_MK3_SNAPSHOT=$PWD/c6rc3 python quick.py "LiDAR 60 deg blind sector/0" "dust: spurious returns 3 %/1" && GYRA_MK3_SNAPSHOT=$PWD/c6rc3 python drop.py 72 6 1000 kin`

## Missing ground and unknown ground (planner.Terrain.update)
- MISSING = drop, closed: the ray should have come back from there and did not, or came back from lower ground of at least 4 cells in 5 x 5. It counts only for directions in which the LiDAR has returned anything at all within 20 s (`eyes`, 72 sectors): a covered sector proves nothing.
- UNKNOWN: a price (0.6 s/m; up to 5 s/m next to a known drop, where it is most likely the same drop), stop 0.10 m before it (0.20 m where a ray is already missing), turning over it at 0.3 m/s at the foot when the sector is covered, and `stack._look`: when it stands before it, it turns until a working sector or the front camera looks there.
- Single deep returns (dust, reflections) used to pull down the ground reference of a whole tile; the true ground round them then passed for something in the air and was never taken in: a doorway became a pit (`fast.alone`, and the lone deep cells at the end of `perception.ElevationMap.update`).
- The wheel encoders stood still in the kinematic simulator until 23 Dec 01:20 UTC: all kinematic results before that for "LiDAR odometry lost" are void.

## Void
**Struck out on 23 Dec 05:00 UTC:** every quick check before that called "pedestrians", "forest", "rooms", "blind corner", "stale map", "maze no map" or "everything" (without "at once"). `navworlds.mk2` took any name, and a name it did not know gave the same
empty default world, which every version passes. It now refuses unknown names. Not affected: maze, mixed, clutter, the 16 sensor-fault episodes, drops, people cases, missions. The real names: `python -c "import bench; from eval_nav2 import SCEN; print(list(SCEN))"`.

`fast.rollout` (what the local planner predicts for each candidate) overwrote its own variable `up` (how fast the speed may grow) as soon as one candidate touched ground steeper than 5 deg; all candidates after it were priced with a wrong acceleration, off by up to hundreds of seconds.
In the code between commits b559175 (15:11, still right) and 4b206bb (23:03, right again). Void are therefore the results of 22 Dec in that time that lead over sloping ground:
- the 8 deg ramp to the terrace and the terrace (daily_round, lost_ball, no_stairs by the ramp), the bridge in the park and the hill (daily_round, time_trial), the passage (daily_round, time_trial, night_watch), all mission times and ramp numbers (`ramp`: over5, askew, turned) from those runs;
- the slope worlds of 8, 12 and 20 deg, with and without rules. Not touched: drops, kerbs, crowds and Mk2's other worlds on level ground.
The test that finds it: `python tools/ordertest.py`: the same candidates in another order, and one by one, must give the same prices to the last digit. PASS now; the old code fails it in 19 of 20 cases. Run it after every change in fast.py.

## What the next owner must know
- Files: perception.py (elevation map, fine map, tracker), planner.py (Terrain; GlobalPlanner = far + near field; Atlas = whole given map), local_planner.py + fast.py (MPPI, numba), stack.py (behaviour, 10 Hz), mission.py (orders), play.py (missions in the quarter), bench.py (Mk2's 13 scenarios plus kerbs, slopes, rubble, crowd), simworld.py (simulated sensors, odometry; `KinSim` = no forces).
- Controller: always set `GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c6rc3` (candidate; last released one: tools/c5); mk3/control is work in progress until "c6" is announced.
- `play.py <mission> [--full] [--until s] [--keep folder] [--go-on file] [--rec file]`. `--keep` writes the whole state every 10 s (needs `pip install cloudpickle`), `--go-on` drives on from one; identical in the kinematic simulation, not checked in full physics. Full physics runs about 20 times slower than real time on a loaded core.
- `test_mission.py` (patrol, follow, turn, cross, closed, battery, fall; kinematic) takes 11 min on a loaded machine (4 min of CPU); one name at a time is quicker: `python test_mission.py patrol`.
- How well the map knows an edge: table in mk3/README.md, measured with tools/edgelook.py. A drop never waits for the 95 %: over 60 mm down, or no ground seen, closes at once.
- Tools: ordertest.py (after every change in fast.py), quick.py (regression), drop.py (approaches to drops), edgetest.py, adversary.py (tries to drive it over edges), stairmap.py and rimbias.py (how exactly the map shows stairs and rims), stoptest.py, playdbg.py (mission with pictures), mk2.sh (Mk2 on the same seeds).
- One rule for drops, in stack._feet and local_planner.View: distance to the rim as freshly seen, minus 0.20 m, minus what the odometry may have slipped since; speed so that it stops within that.
- Slope rules (planner.Caps.ramp_rules, off with GYRA_NORULES=1): across at most 5 deg, along at most 12, no turning above 5, no waiting on slopes near people. 12 and 20 deg benchmark worlds are therefore "closed by the safety rule"; `bench.py --norules` gives the ability, not allowed in use.
- PEOPLE, two lines in every table: "robot moved towards somebody, or touched them while moving itself" (0 allowed) and "somebody walked into the standing robot" (shown beside it, does not block; `people` in the result of play.py, `ran_into_it` in bench.py). In the total of the benchmark both count, as for Mk2.
- WALKERS of the missions (`play.Actors`) since 23 Dec 05:10 UTC: who looks keeps 0.75 m from the axle and 0.35 m from an arm; one in ten (by mission, seed and name) does not look and knows only the 0.75 m, which end INSIDE the reach of the arms. All numbers from before: "old walkers", nobody knew the arms.
- LIMIT: standing, the arm tips reach 0.53 m from the axle, and there is no shorter posture on which it stands safely among people (control/; as a ball it would roll away when leaned on). A standing robot does not give way either: one attempt (a step back along its axis) did not help with somebody behind it, and was taken out.
- Before a counted run: `tools/freeze.sh <what for>` keeps the code (tools/frozen/).
- Seeds: tuned on 500, 700, 100. Block 7000 is for the one final run and has never been looked at.
- Not protected or not true to life: steps that no sensor has seen (only driven slowly); GLASS IS SOLID for the simulated LiDAR and cameras; wet ground and glare are not simulated; 150 mm drops are a real risk (an older version fell there, 34 deg); ground seen through a steel grating is taken for the ground (cure: two grounds per map cell, chosen by the height the robot stands on).
- Odometry in the missions is an error model measured from mk3/slam's filter, not the filter itself; own scan matching (match.py) is used only when the LiDAR odometry is lost. slam hands maps over by `Autonomy.new_map(prior, p2m, number, sure)` (written, not tested). Objects from recognition: `p["objects"]`, only ever adds caution.
