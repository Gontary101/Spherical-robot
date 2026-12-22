# Object recognition (state 22 December, 20:51 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 22 December, 20:51 UTC.
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures, 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- Works, tested (25 tests): what a name changes (`seen.py`), camera model of the fast simulation (`sensor.py`), whom to follow by name (`follow.py`). None of it is in autonomy/ yet.
- Missions: NO valid result with names yet. Every run with names before 20:50 is void (trial.py counted 549 pieces of chairs and bicycles as things of their own; and four faults of the rules, all repaired).
- Running, one job at a time (2 cores): bollards at night, then "follow me" on the tuning seeds 0 and 1, then no_stairs seed 1.
- Next: 1. bollards: at most 1.3 times the time without names (70 s for seed 0). 2. freeze a copy; "follow me" on seeds 10 to 17, with names against autonomy's own new follow code (do not look at these seeds before).
  3. "lost ball", 6 seeds. 4. README "Missions". 5. give autonomy the lines for stack.py, or keep the simpler way if recognition brings nothing.
- Blocked by: free cores on the rented machines (controller c6 and the body go first), nothing else.
- Go on with: `cd mk3/recognition && python test_recognition.py && GYRA_MK3_SNAPSHOT=../autonomy/tools/c5 UNTIL=130 python trial.py follow out.jsonl with day 0-1 stops` (then the same with `without`; 4 to 17 minutes a seed and core).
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
