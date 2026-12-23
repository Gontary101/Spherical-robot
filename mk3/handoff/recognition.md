# Object recognition (state 23 December, 10:55 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 23 December, 10:55 UTC. **Freezing; names are OFF by default.** "Follow me" is out of the film and off, whatever the last table says (order of the coordinator). No more tuning.
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Costs by day where no name is needed: 3 % more time (5 pairs of drives, at worst 6 %), 0 touches, `less` = 0.
- Weak, measured: night 20 m with 8 false people (nearly all bollards) and 1 of 4 balls; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- **"Lost ball" is not safe to show as it is:** by day 2 of 6 found (6 and 7 cm off), 3 of 6 report a ball that is not there. Cause known (threshold 0.15 for the search and a second look that is none, README "Lost ball"), repair proposed there, not tried.
- **Bollards at night are NOT solved** (64 m, autonomy 65b87257, one drive each, 0 touches). Seed 0: 104 s with names, 72 s without. Seed 1 arrives with neither; with names it stands 89 s in one piece ("going round a person").
- **"Follow me" is not reliable.** 1 of 6 before the second round, 1 of 2 whole drives after it. Cause left: the guide stops right beside or behind a bicycle rack, and shape alone cannot tell them from it. Way out, not tried: README "How to make follow me robust".
- RUNNING: "lost ball" without names (seeds 0 to 5, only for the time it takes).
- NEXT, both wait for autonomy's frozen successor of cc95b16d: (1) the "follow me" table once, `python3 many.py <folder> with 20 21 22 23 24 25 0 1 2 3 4 5` on "speed" (stops by itself when 10 of 12 and 5 of 6 cannot be reached any more); (2) night seeds 0 and 1 with names. Then README and this note are final.
- Seeds 10 to 17 have never been driven; they stay untouched for whoever goes on.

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
