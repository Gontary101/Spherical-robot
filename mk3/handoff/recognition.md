# Object recognition (state 22 December, 20:30 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## State
- Steps 1 to 3 done and accepted: D-FINE-S (Apache-2.0, trained on COCO only), measured on rendered and real pictures.
- Step 4 done: `seen.py` holds the rule and the table by class. A name adds caution or meaning and never takes away an obstacle, a track or a limit (test_rule).
- Step 5 running: sensor model of the fast simulation (`sensor.py`), missions "follow me" and "lost ball" with and without recognition (`trial.py`). Results: README, "Missions".
- Long drives (40 m by day, 20 m at dusk, 20 m at night): day 0 false entries, 9 of 10 people, 7 of 7 balls. Night 8 false people, nearly all bollards. That is the number for the measured version.
## How to use it
- Real robot: `detect.Detector(name, model.onnx)(picture)` -> `fuse.position(cls, box, depth, scan, pitch, ground, known=...)` -> `memory.take(m, pictures)` -> `p["objects"] = m.objects(t, z)`.
- Fast simulation: `sensor.Eyes(light, seed).look(...)` instead of the first two; the same memory and the same `p["objects"]` after it. The class `Eyes` in trial.py shows how the truth of the simulation goes in.
- In the stack: `seen.Seen().step(t, xy, yaw, p["objects"], tracks, cloud)` once per tick right after the tracker, then rows() for people, movers added to the tracks, closed added to the planner's extra places, v_max by min().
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
