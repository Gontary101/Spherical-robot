# Object recognition (state 22 December, 18:30 UTC)
Everything is in mk3/recognition; results, licences, sources and what is assumed: recognition/README.md. Raw counts: results.json (picture alone), confirm.json (with size, map, second look).
## State
- Steps 1 to 3 done: network chosen (D-FINE-S, Apache-2.0, trained on COCO only), test pictures made, measured. Steps 4 (tracks with a class) and 5 (missions) not begun; `fuse.py` and `memory.py` are their first parts.
- By day 108 of 113 people found, 48 of 49 of those seen only up to the hip; ball 42 of 56, half hidden 1 of 11. Night: 30 of 53 people, 9 of 33 balls.
- False alarms per picture by day 0.13, with size and map 0.07, entries in the map after a second look 0 in 13 short drives. At night 2 false people in 6 drives.
- Place: person and ball up to 3.5 m 4 to 7 cm (median, middle of the thing). Gross errors when something stands in front: 20 of 24 too near.
## How to use it
- `detect.Detector(name, model.onnx)(picture)` -> `fuse.position(cls, box, depth, scan, pitch, ground, known=...)` -> `memory.Memory.look(...)`; `candidates("person")` for caution at first sight, `entered(cls)` for the map. `fit False`: the class is dropped, the obstacle stays.
- An sd of about 5 cm in the result does not contain the gross errors: treat about one half hidden thing in four as up to several metres too near.
## Traps
- The upper 720 x 720 pixels go through the network, nothing else. The picture is turned upright first.
- The suitcase model is half a case; `truth.py` marks views of its open side. All cars of the scene lie under a cover.
- `truth.py` reads demo/world/out/visible.npz: it must belong to the scene that was rendered (checked for J3 with the mesh file of J4: 0 of 905 things differ).
- Do not cast LiDAR rays in Blender (55 s per picture); `fuse.scan_from_depth` does it in 0.2 s. Do not hide objects between pictures, move them away (63 s against 3.8 s per picture, together with the point before).
- Weights, photographs and pictures are not in git: addresses in README.md and photos.json, pictures can be made again from plan.py (29 minutes of a T4).
## Open
1. Go-ahead for steps 4 and 5; to agree with autonomy: which threshold in the dark, what a candidate "person" changes, hit rates for the fast simulation from results.json / confirm.json.
2. Not measured: run time on the Orin NX (estimate 11 to 19 ms), a dog in the scene, uncovered cars, rain, the rear camera, more than 1.2 m of driving.
3. No network of this kind knows "door". No COCO network is free of non-commercial photographs in its training: the owner has to know that (README, "The network").
4. Camera: heads are never seen up to 3.5 m (0 of 97). Not needed for the two missions; a proposal for hand signs is in the README.
