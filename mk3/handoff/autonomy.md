# Autonomy (mk3/autonomy/) - handoff, 22 Dec 10:50 UTC
State: whole stack runs (perception, planner, local_planner, stack, mission, bench, play = missions in the quarter). Nothing is frozen, the final benchmark has not been run.
Control: use only c5 (`GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c5`), not the present mk3/control; wait for control's announced "c6". Stairs are closed at every size (planner.Caps.stairs).
Tools in autonomy/tools: drop.py (drop-off approaches), fallreplay.py (exact replay of a recorded run without the planner, for control), standtest.py, approach3.py (kerbs), quick.py (regression, kinematic), playdbg.py (mission with pictures), qw.py (checks the quarter), rem.sh (rented cores), mk2.sh (Mk2 on the same seeds).
Last numbers, none of them final:
- Drop-off, full physics, trial with code that has changed since: 1 m 0 of 50 over the edge, closest tyre 0.30 m, closest foot 0.00 m; 150 mm 0 of 50, tyre 0.27 m, foot 0.16 m. Many runs never came near the edge.
- Missions, kinematic, one run each: no_stairs 32.6 s, first_aid 47.7 s, 0 touches both; daily_round reached 12 of 20 steps, then stuck at a plant (moved since).
- no_stairs in full physics FAILED: 99 s, gave up 6.8 m from the desk, 0 touches, 0 falls, largest shock 1.85 g (limit 1.5 g).
Changed this morning, compiles, NOT yet verified: feet keep 0.10 m from drops (Terrain.drop/rim, stack._feet); the whole-map planner learns only measured, lasting closures (Atlas.learn; false closures caused the failed run); too narrow a way is closed for 60 s, then detour or step reported as not done (Atlas.jams); "touched something" no longer fires while speeding up; Sim starts with the feet on the ground.
Next: 1. quick.py and drop.py kin, then missions kinematic (all seven, and daily_round with `--moved tubplant3_:3.53,-0.12`); 2. no_stairs and first_aid in full physics; 3. after c6: freeze, 60+ counted approaches per height on new seeds, then bench.py seed0 7000 (never used so far; tuned on 500, 700, 100) and Mk2 on the same seeds.
Known faults:
- c5 falls on uneven slabs, even standing still: 2 of 12 placements fell, one more leaned 33 deg, with a step of about 40 mm between the tyres. Recorded runs: rerun `OLD=1 ALL=1 REC=falls drop.py 21 1 1000 full 4|10|26` and `22 1 150 full 3|40`.
- The planner alone has to keep the robot from backing over edges (c5 does not check).
- Never tried: follow, dock, events and recorder in play.py in full physics; no ball detection in lost_ball.
- Localisation is ASSUMED odometry (truth plus about 1 % drift, simworld.Odometry) with my own scan matching on top (match.py); no LiDAR odometry has been run on raw scans. Raw scans and IMU: tools/drive.py + tools/scans.py; SLAM is in mk3/slam.
- GLASS IS SOLID in the simulation, for LiDAR and depth cameras; in reality both mostly see through it. The robot is therefore safer near glass here than it would be. Open, after the missions: let rays through except nearly straight on, known glass closed on the given map, frames as the hint, low speed near suspected glass.
Object recognition enters here (interface only, not written): `Autonomy.step(p)` with `p["objects"]`, a list, empty or absent when nothing is recognised, of `dict(cls="person", conf=0.0..1.0, xyz=(x, y, z), size=(l, w, h), t=stamp)`; xyz = centre in the odometry frame, t = time of the picture.
- Tracker (perception.py): object nearest to a track gives it a class (votes over time); a "person", "dog" or "bicycle" that stands still becomes a track before it moves. The class sets speed limits and margins. It only ever adds caution: an unrecognised thing stays an obstacle.
- Map: static classes ("car", "chair", "ball") as labels beside the elevation map, `nav.objects(cls)` -> list of (x, y, size, conf, t).
- Missions: lost_ball asks `nav.objects("ball")`, follow_me takes tracks of class "person" only. With an empty list both work as today.
