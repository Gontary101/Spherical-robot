# Object recognition (state 23 December, 01:32 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 23 December, 01:32 UTC.
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- Bollards at night, 64 m, ONE seed (0): 84.9 s without names, 110.3 s with (1.30 times). Seed 1 arrived neither with nor without names (cause in the planner, since changed; not measured again).
- The touch at 94.8 s (seed 1, with names) is EXPLAINED: "no progress: making room and looking again" (stack._escape) asked for up to 0.5 m/s towards a person 0.9 m ahead; it picks its direction from the map, which leaves people out. Not a name's doing in that moment. WITHDRAWN: "the tracker puts them 0.16 m too far away" was my mistake (odometry places compared with map places). Autonomy's cure is in the working tree: `stack._gate`, the last step before the controller, and slow walkers coming straight at the robot are tracked now. The touch itself has not been replayed with it.
- VOID: every "follow me" figure with names before 23 December 00:29 (dev_f1, f3, f4: 45 to 70 %): the robot never turned while "looking around", stack.py ignored a new heading at the same place. Also everything with names before 20:50 on 22 December.
- New, tested, not measured in full drives: lost = looks around 9 s, goes once to where the person was seen last (0.6 m/s, 15 m, seen ground only, no road), looks all round 12 s, says "lost", waits there.
- New in every drive: `less` = how often the planner lacked somebody it would know without names, or could drive faster (must be 0); `near` = smallest free distance to a person, arms included; `crept` = metres the robot itself went nearer below 1 m; a touch is judged by who took off more of the distance in the last second.
- "Follow me" with names, tuning seeds, first valid figures (code of 00:29, before autonomy's gate): seed 0 right 74 %, lost the person at 106 s; seed 1 right 84 %, arrived. 0 touches, `less` 0. Without names: waiting in the queue.
- Repaired since, tested, not measured: search starts where the CAMERA saw them last (`follow.back`); a forgotten name does not return under its old number. In the queue (qA.txt, qB.txt): both seeds again with autonomy's gate, no_stairs seed 1, bollards.
- Next: 1. "follow me" under 65 % right on seeds 0 and 1: stop there and write it down. 2. "lost ball", 6 seeds. 3. lines for stack.py, or keep the simpler way if names bring nothing.
- Counted once, only after autonomy's gate is in, seeds 0 and 1 are without a touch, and a freeze: "follow me" seeds 10 to 17. Wanted: 0 touches, at most 3 s in all with a wrong person per run, right at least 80 % of the time, 7 of 8 arrive.
- Go on with: `cd mk3/recognition && python test_recognition.py && GYRA_MK3_SNAPSHOT=../autonomy/tools/c6rc2 UNTIL=130 TRACE=1 python trial.py follow out.jsonl with day 0-1 stops` (then `without`; 5 to 17 minutes a seed and core).

## How to use it
- Real robot: `detect.Detector(name, model.onnx)(picture)` -> `fuse.position(cls, box, depth, scan, pitch, ground, known=...)` -> `memory.take(m, pictures)` -> `p["objects"] = m.objects(t, z)`.
- Fast simulation: `sensor.Eyes(light, seed).look(...)` instead of the first two; the same memory and the same `p["objects"]` after it. The class `Eyes` in trial.py shows how the truth of the simulation goes in.
- In the stack: `seen.Seen(known).step(t, xy, yaw, p["objects"], tracks, cloud)` once per tick right after the tracker, then rows() for people, movers added to the tracks, closed added to the planner's extra places, v_max by min().
  trial.py, class `Seeing`, does this from outside without touching autonomy/.
- Whom to follow: `follow.again` in place of `Mission._again`, `follow.look` while somebody is lost (trial.py, class `Following`).
- Thresholds: `sensor.thresholds(light, search)`. In the dark the lower one for people, while a ball is searched for the lower one for balls.
## Traps
- The upper 720 x 720 pixels go through the network, nothing else. The picture is turned upright first.
- A robot that stands still never gets a second look (it needs 25 cm of driving): whoever is seen then has a name, but is not entered. A name must end when its place is empty, or the robot follows nobody.
- The camera sees 43 degrees to the front and the same to the rear. Who walks out of that is carried on by the LiDAR's tracker, if it has a track by then.
- The sd of a place (about 5 cm) does not contain the gross errors: one half hidden thing in four is up to several metres too near.
- The model of the camera is too kind at night (2.3 false people where 4 were measured) and useless for chairs (too few on the drives).
- The suitcase model is half a case; `truth.py` marks views of its open side. All cars of the scene lie under a cover. There is no dog in the scene.
- `truth.py` reads demo/world/out/visible.npz: it must belong to the scene that was rendered (checked for J3 with the mesh file of J4: 0 of 905 things differ).
- Do not cast LiDAR rays in Blender (55 s per picture); `fuse.scan_from_depth` does it in 0.2 s. Do not hide objects between pictures, move them away (63 s against 3.8 s per picture, together with the point before).
- Weights, photographs and pictures are not in git: addresses in README.md and photos.json; pictures can be made again with plan.py (29 + 10 minutes of a T4).
- cpu.sh get returns .py files as notebooks (their checksums never match); a stopped `cpu.sh run` can leave its job running on the machine: look with `cpu.sh jobs`.
## Open
1. Not measured: run time on the Orin NX (estimate 11 to 19 ms), a dog in the scene, uncovered cars, rain, real pictures from the rear camera (it is modelled like the front one), more night drives after the fix for bollards.
2. A product for sale: no COCO network is free of non-commercial photographs in its training (README, "The network"). For this project Apache-2.0 on code and weights is enough (decided).
3. No network of this kind knows "door": doors come from the map.
4. Camera: stays as it is (decided). Heads are never seen up to 3.5 m (0 of 97); a proposal for hand signs is in the README.
