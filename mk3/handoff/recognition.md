# Object recognition (state 23 December, 06:55 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 23 December, 06:55 UTC. **Names are OFF by default in missions** until bollards at night are cured (order of the coordinator).
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- **Bollards at night are NOT solved** (64 m): with names, autonomy 8e128b7c, neither seed gets through: seed 0 drives to and fro beside the crossing until 200 s, seed 1 ends at 117 s "everything around it is closed". Longest stand 7.4 s (85 s before). Without names only on an older version (7b6d3c69): seed 0 through in 188 s, seed 1 fails. Both on one copy are queued.
- "Follow me" with ONE belief which person is the guide (`belief.py`, README "Whom to follow"), FIRST version, autonomy 8e128b7c, old walkers: **1 of 4 arrives** (seed 0; right 88, 53, 73, 72 % in seeds 0, 1, 4, 5; 6.3 s behind somebody else in seed 1; 0 touches). Seeds 2, 3 stopped, not driven to the end.
- With the TRUE guide handed over (`oracle`, test only): seed 0 arrives, seed 1 does not: the robot stands 96 s at (3.9, -2.6), "everything around it is closed". That is driving, not recognition. Autonomy could not make it happen again (same version, centimetres of difference from 36 s on): cause unknown, not cured. One drive per seed contains chance.
- Repaired since, round CLOSED (no change to the belief any more): the guide is only given up to somebody within 1.2 m of them; whoever may be the guide is approached once per search; a new number is not a new person. **1 of 3 arrives**: seed 1 (right 93 %), but seeds 4 and 5 lose the person at the same corner as before (72, 74 %; 0 s behind somebody else, 0 touches).
- Known and left: passing close to a thing, the LiDAR track of the guide can stay on the thing, or the belief is split between guide and things (seeds 4, 5). It is noticed after 2 to 6 s; by then the guide is round the corner, and within the 30 s of search the robot does not get near them. This is what loses the person.
- NEXT TABLE, one frozen copy, new walkers, all columns of a seed on one machine: seeds 0 to 5 and 20 to 25 with names, without, oracle. It waits for autonomy's word (its sets of drops and sensor faults). IN if 10 of 12 arrive, right at least 80 %, 0 touches while the robot moves, at most 3 s behind somebody else, and better than without names. OUT: not in the film, README says "not reliable".
- Seeds 0 to 5 were used for the repair; they and 20 to 25 only decide whether seeds 10 to 17 are spent. **Proof is 10 to 17 alone; not driven.**
- Limits known: people dressed alike (small worlds: 1.6 % of the time behind somebody else, once 14 s in one piece), nothing readable beyond 6 m, clothes measured on 7 artificial people only.
- After that: bollards at night (at most 1.3 times), "lost ball" (6 seeds), lines for stack.py only if names bring something.
- Go on with: `cd mk3/recognition && python test_recognition.py && GYRA_MK3_SNAPSHOT=../autonomy/tools/c6rc2 UNTIL=180 TRACE=1 python trial.py follow out.jsonl with day 0-5 stops`, then `without` and `oracle`, then `trial.py table out.jsonl` (15 to 25 minutes a seed and core).

## How to use it
- Real robot: `detect.Detector(name, model.onnx)(picture)` -> `fuse.position(cls, box, depth, scan, pitch, ground, known=...)` -> `memory.take(m, pictures)` -> `p["objects"] = m.objects(t, z)`.
- Fast simulation: `sensor.Eyes(light, seed).look(...)` instead of the first two; the same memory and the same `p["objects"]` after it. The class `Eyes` in trial.py shows how the truth of the simulation goes in.
- In the stack: `seen.Seen(known).step(t, xy, yaw, p["objects"], tracks, cloud)` once per tick right after the tracker, then rows() for people, movers added to the tracks, closed added to the planner's extra places, v_max by min().
  trial.py, class `Seeing`, does this from outside without touching autonomy/.
- Whom to follow: `belief.Belief.step(...)` every tick with all tracks, `p["pictures"]` (single pictures) and the point cloud; `state()` says follow, unsure or search; `belief.Search` while they are out of sight (trial.py, class `Following`).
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
- `cpu.sh sync` never deletes: after a file has been removed here, sync under a NEW name, or the old file stays there.
- cpu.sh get returns .py files as notebooks (their checksums never match); a stopped `cpu.sh run` can leave its job running on the machine: look with `cpu.sh jobs`.
## Open
1. Not measured: run time on the Orin NX (estimate 11 to 19 ms), a dog in the scene, uncovered cars, rain, real pictures from the rear camera (it is modelled like the front one), more night drives after the fix for bollards.
2. A product for sale: no COCO network is free of non-commercial photographs in its training (README, "The network"). For this project Apache-2.0 on code and weights is enough (decided).
3. No network of this kind knows "door": doors come from the map.
4. Camera: stays as it is (decided). Heads are never seen up to 3.5 m (0 of 97); a proposal for hand signs is in the README.
