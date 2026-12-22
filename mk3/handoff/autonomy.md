# Autonomy (mk3/autonomy/): perception, map, planner, missions

## Now
22 Dec 20:30 UTC. Nothing is frozen; the final benchmark has not been run. All results below are with the old controller snapshot c5.
- Works, fast (kinematic) simulation: night watch 5 of 5 steps, 117 s; bridge to hill 25 s; false "people" at vans, benches and walls 160 -> 0 on one leg, 520 -> 11 on another.
- Works, full physics: 1 m drop 30 runs and 150 mm drop 30 runs, no foot and no tyre over the edge, closest foot 0.12 m (reserve 0.24 m; the present 0.20 m plus slip term has not been run yet).
- Works: stairs seen from the notch of a step: next riser -24 +- 18 mm (map shows it too near), rise 0 +- 4 mm. Climbing stairs stays closed for the planner (`planner.Caps.stairs`).
- Running: all seven missions, kinematic, one by one, and daily round with a plant in the way.
- Open now: time trial turns away at the bridge (x 41.6, y -1.2) when it comes at an angle and goes a long way round; follow me loses the person behind the cafe tables (reported, not hidden).
- Next: 1. that bridge; 2. all seven kinematic in one table; 3. daily round in full physics with c6, state saved every 10 s, then seven recordings for the film from those states; 4. the other six; 5. drop runs, 100 per height; 6. freeze, benchmark seed 7000, Mk2 on the same seeds.
- Blocked by: controller c6 (mk3/control, not released yet) for steps 3 to 6.
- Go on with: `cd mk3/autonomy && GYRA_MK3_SNAPSHOT=$PWD/tools/c5 python play.py time_trial` (kinematic, prints every decision; 5 to 15 min)

## What the next owner must know
- Files: perception.py (elevation map, fine map, tracker), planner.py (Terrain; GlobalPlanner = far + near field; Atlas = whole given map), local_planner.py + fast.py (MPPI, numba), stack.py (behaviour, 10 Hz), mission.py (orders), play.py (missions in the quarter), bench.py (Mk2's 13 scenarios plus kerbs, slopes, rubble, crowd), simworld.py (simulated sensors, odometry; `KinSim` = no forces).
- Controller: always set `GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c5`; mk3/control is work in progress until "c6" is announced.
- `play.py <mission> [--full] [--until s] [--keep folder] [--go-on file] [--rec file]`. `--keep` writes the whole state every 10 s (needs `pip install cloudpickle`), `--go-on` drives on from one; identical in the kinematic simulation, not checked in full physics. Full physics runs about 20 times slower than real time on a loaded core.
- `test_mission.py` (patrol, follow, turn, cross, closed, battery, fall; kinematic) takes many minutes on a loaded machine; one name at a time is quicker: `python test_mission.py patrol`.
- Tools: quick.py (regression), drop.py (approaches to drops), edgetest.py, adversary.py (tries to drive it over edges), stairmap.py and rimbias.py (how exactly the map shows stairs and rims), stoptest.py, playdbg.py (mission with pictures), mk2.sh (Mk2 on the same seeds).
- One rule for drops, in stack._feet and local_planner.View: distance to the rim as freshly seen, minus 0.20 m, minus what the odometry may have slipped since; speed so that it stops within that.
- Slope rules (planner.Caps.ramp_rules, off with GYRA_NORULES=1): across at most 5 deg, along at most 12, no turning above 5, no waiting on slopes near people. 12 and 20 deg benchmark worlds are therefore "closed by the safety rule"; `bench.py --norules` gives the ability, not allowed in use.
- Seeds: tuned on 500, 700, 100. Block 7000 is for the one final run and has never been looked at.
- Not protected or not true to life: steps that no sensor has seen (only driven slowly); GLASS IS SOLID for the simulated LiDAR and cameras; wet ground and glare are not simulated; 150 mm drops are a real risk (an older version fell there, 34 deg); ground seen through a steel grating is taken for the ground (cure: two grounds per map cell, chosen by the height the robot stands on).
- Odometry in the missions is an error model measured from mk3/slam's filter, not the filter itself; own scan matching (match.py) is used only when the LiDAR odometry is lost. slam hands maps over by `Autonomy.new_map(prior, p2m, number, sure)` (written, not tested). Objects from recognition: `p["objects"]`, only ever adds caution.
