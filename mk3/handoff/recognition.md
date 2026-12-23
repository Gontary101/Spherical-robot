# Object recognition (state 23 December, 04:20 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 23 December, 04:20 UTC. **Names are OFF by default in missions** until bollards at night are cured (order of the coordinator).
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- **Bollards at night are NOT solved** (64 m, autonomy 7b6d3c69): without names seed 0 through in 188 s, seed 1 fails ("no way there"); with names neither is through in 200 s, seed 1 stands 101 s, 85 s in one piece. The earlier "1.30 times" is void.
  In part of that stand no name was near and none closed a place; autonomy has since cured a stand of this kind. The run is in the queue again (nw01), with the gate's reason printed.
- "Follow me", old chain of rules: with names right 56 and 79 % (seeds 0, 1), without 74 and 71 %, nobody arrived by 130 s. It brought nothing and is thrown away.
- "Follow me", new: ONE belief which person is the guide (`belief.py`, README "Whom to follow"). First version, seeds 0 and 1: right 89 % twice, both arrived, somebody else at most 0.6 s, 0 touches. Two seeds prove nothing.
- Running: seeds 0 to 5 with names, without, and with the TRUE guide handed over (`oracle`, test only), all on one copy (autonomy 8e128b7c, recognition eeba667f; `cat *.py | md5sum`).
- IN OR OUT, fixed before: at least 5 of these 6 arrive, right at least 80 %, 0 touches, at most 3 s behind somebody else in each. Else "follow me" stays out of the film. One round of repair is left. Counted seeds 10 to 17: not driven, wait for autonomy.
- Limits known: people dressed alike (small worlds: 2.0 % of the time behind somebody else), nothing readable beyond 6 m, clothes measured on 7 artificial people only.
- Every drive records `less` (what the planner lacked because of a name: must be 0), `near` (smallest free distance to a person), and who came nearer before a touch.
- Next: 1. the table. 2. one repair at most. 3. bollards at night, at most 1.3 times. 4. "lost ball", 6 seeds. 5. lines for stack.py only if names bring something.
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
