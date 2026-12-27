# Object recognition (state 23 December, 12:45 UTC, frozen)

### Additional development replay

The [six daylight prefixes](../recognition/report_study/RESULTS.md)
separate a current two-view observation from a remembered label. The first
rule abstains on the only correct report. A later geometric check recovers
that opportunity offline and can still accept a plausible lookalike.
No new decision goes into navigation. [Reproduction and tests](../recognition/report_study/README.md)
include 33 unit checks and the six compact logs. Seeds 10 through 17 remain
reserved for a frozen protocol.

### Earlier baseline
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look), way.json (long drives), way_after.json
(the same after a fix made because of them: not an untouched number).
## Now
- 23 December, 12:45 UTC. **FROZEN** (`cd mk3/recognition; LC_ALL=C cat *.py *.json | md5sum` = 7d925173). **Names are OFF by default**; "follow me" is out of the film. No run is open.
- Works, measured: network D-FINE-S (Apache-2.0). Day: person 108 of 113 single pictures; 40 m of driving with 0 false entries, 9 of 10 people, 7 of 7 balls. Place of person and ball up to 3.5 m: 4 to 7 cm (median).
- Costs by day where no name is needed: 3 % more time (5 pairs of drives, at worst 6 %), 0 touches, `less` = 0 (a name never took anything from the planner, in every drive).
- **"Follow me" is not reliable: 2 of 6 fresh drives arrive** (seeds 20 to 25, navigation 37b8935d, controller c6), right person 63 to 99 %, up to 8.3 s behind somebody else, 0 touches. Not compared with "without names" on these seeds.
- **"Lost ball" is not safe to show as it is:** by day 2 of 6 found (6 and 7 cm off), 3 of 6 report a ball that is not there (navigation cc95b16d, c6rc3). Cause known, repair proposed, not tried: README, "Lost ball".
- **Bollards at night are not solved.** Frozen version with names: seed 0 arrives in 167 s, seed 1 is not over after 200 s, longest stand 5.9 s (it was 89 s), 0 touches; "without" was not driven with it. 8 false people in 20 m remain the published number.
- Weak: 1 of 4 balls on the drives at night; ball half hidden 1 of 11; one half hidden thing in four placed up to metres too near.
- NEXT, if somebody goes on: (1) the report of the ball: again above 0.30, from at most 2.5 m, from another side, on new seeds; (2) a mark for the guide (README, "How to make follow me robust": reflectivity, a scan of a real vest first); (3) why seeds 20 to 22 lose the guide (traces of the drives are not in git).
- Seeds 10 to 17 have never been driven: keep them for the proof. 0 to 5 and 20 to 25 have been looked at.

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
