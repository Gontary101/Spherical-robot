# Gravité · Mk3

This directory defines a complete, labelled engineering film. The 22 cuts use
3,043 pictures at 24 Hz, corresponding to exactly 6,086,000 stereo PCM sample
frames at 48 kHz. The [engineering notes](../../../../handoff/film_edition.md)
describe the scope and limitations of each experiment.

### Inputs

Use the scripts in this directory with a clean checkout of commit
`ef4e9f8884c524935d52e3249b9ee3cea5057d8e` on `main` for the base tree.
It has the same files as the original production revision `242e07e`.
See [replay sources](../../../../README.md#recover-earlier-work). The tree includes the
updated batch handling in `robot_shots.py`. The table `inputs.sha256` names the
expected paths and bytes. Extra material is required outside Git.

* Supply the ten files listed in `robot.sha256` from the corrected layout and
  second corrected assembly trajectory (edition 47, plan `8927570f` and proof
  `49a541d0`). All shots share one surface. The two revised files apply
  only to the insertion trajectories in `r_assembly`. [The comparison](compare.json)
  and [the other studio controls](common.json) preserve the earlier evidence
  for plans filmed before the change. See [the scope of the tests](../../../../handoff/film_edition.md).
* Provide the 14 takes in `edition.json` as `<name>.json` plus the original
  `round_lane.json`. The shot builder loads the original timeline first. The
  six seconds in the market then use `follow_leg4` and the selected camera.
  `plan.json` records this selection for the score. Do not assign it to FILM.
* Supply the matching campus and workshop Blender projects, the actor library
  and gaits, plus the four Poppins fonts. See [assets](../../ASSETS.md) and
  [credits](CREDITS.txt). A visually similar rebuild can have a different hash.
  The programme checks deliberately reject changes to the edition.
* Keep the original PCM master and journal together. An MP3 listening copy
  discards data the verification uses.

The render environment used Python 3.11, bpy 5.0.1, NumPy 1.26.4, SciPy,
python-fcl, Rtree, trimesh, zstandard, Pillow, OpenEXR, OpenColorIO and
opencv-python-headless 4.10.0.84. GNU patch, FFmpeg and ffprobe with libx264,
AAC and the ebur128 filter must be on PATH. The image pass uses a GPU with
OptiX or CUDA. Host-only preflight and postprocessing work without one. A
CPU preview normally loads reduced scenery. A separate full-scene CPU
job for `push` explicitly disables this option (`BF.DIET = False` before
loading the shot). It uses the registered 1,920 × 1,080 camera, the same
80-sample ceiling and adaptive noise threshold, with Open Image Denoise
on the CPU. The choice of device can change individual pixel values.

### Rehearsal and rendering

The commands below assume a shell in this directory, a fresh output directory,
a complete checkout at the stated commit and absolute paths in shell variables.
Use a trusted checkout. Input validation detects drift, while running third
party Python or Blender files still requires normal trust in their origin.

```sh
python3.11 -B -m unittest -q test_delivery test_produce
python3.11 -B produce.py stage "$ROOT" --checkout "$CHECKOUT" \
    --robot "$ROBOT" --takes "$TAKES" --assets "$ASSETS"
p=(--studio "$WORKSHOP" --campus "$CAMPUS" --python "$BPY")
python3.11 -B produce.py check "$ROOT" "${p[@]}"
python3.11 -B produce.py test "$ROOT" "${p[@]}"
python3.11 -B produce.py all "$ROOT" "${p[@]}"
```

Staging copies files by default. Use `--link` to share local immutable data.
The preflight loads each camera, time origin, record and quality preset and
checks the assembly pass. It does not trace rays. The assembly program is
made by applying `assembly.patch` to the exact picture script without fuzzy
matching. Geometry and playback code must agree with the static and moving
assembly proofs. The market walk uses a separate, signed `lane.patch` and
the `walk.patch` correction to walker pose, applied in a temporary import
tree. See the [two full geometry checks](observations/lane/) and the
`gait` entry in the edition. The base manifest and takes are unchanged.

The six pedestrian shots use the separate `crowd` entry. Each runs in a
private import tree. The program verifies the walk and the shot list before
loading the stage. `stride.patch` changes the walkers and `crossing.patch`
changes two camera setups. The `people` excerpt starts later in its take.
`crowd.patch` also removes two loose objects on the street from that shot.
The mesh check uses exact vertex indices and refuses a different source.
All six programs retain the original film positions, durations, robot
recordings and CAD. Use the journal and WAV identified in `edition.json`
to match the pan to the crossing. An older score can have exactly the same
duration and fail this check.

Two of those six shots use separate signed set corrections, each based
on the crowd program. The [wide shot](observations/wide/) matches the
flat approach to the recorded stone pavement and uses a smaller plant at
one spot. The [library shot](observations/desk/) adds a book emblem and
safety band on each of two fixed windows. Both directories contain the
original and revised witnesses for every frame. Run `python3.11 -B -m
unittest test_produce` to check the scope, camera, coverage and source
hashes. The full geometric verification itself requires the Blender
projects, the takes and the matching assembly.

The `people` recording also contains a controller announcement during
local frames 112 to 155. A separate copy of the editor imports the
single additional translation in `people_words.patch`. Its words digest
is required for this shot only. The other 21 use the original typography
hash. This change is downstream of rendering, with the same EXR receipts.
The [caption checker](subtitles/) exercises the complete edit.

To distribute shots or retry interrupted work, give one or more shot IDs
after the root. The following two commands render and grade one shot.

```sh
python3.11 -B produce.py render "$ROOT" stairs "${p[@]}"
python3.11 -B produce.py edit "$ROOT" stairs "${p[@]}"
```

A single process owns each shot. Different shot IDs may run concurrently.
A completed HDR sample has a frame receipt committed after both render
passes have closed. The renderer reuses an existing sample only after
checking its checksums and the common metadata. Isolate a corrupted frame
and its receipt before restarting. Changing a camera, take, frame clock or
preset requires a new output directory. Preserve the `out/raw/cinema`
directory when migrating an unfinished shot. Completed shots need just
their MP4, JSON and five-frame JPEG contact sheet from `out/cut` for conform.
The editor tests all expected frame receipts, including the fog passes in
visible spaces, and grades scene-linear HDR through the film response curve.
It does not fill missing frames.

### Conform and audit

```sh
d=("$ROOT/out/cut" "$ROOT/out/cut" "$JOURNAL" "$WAV")
python3.11 -B deliver.py "${d[@]}" --check r_parts home stairs
python3.11 -B deliver.py "${d[@]}" --assemble "$DEST/Gravite.mp4"
python3.11 -B deliver.py "${d[@]}" --verify "$DEST/Gravite.mp4"
```

For distributed work the first argument can point to the receipts and JPEGs
and the second to the videos. The output path must be new. Conform checks
inventory, the exact source recordings and scene identifiers, camera motion,
source times, per-image receipts, cut order and the matching score. It joins
the H.264 pictures without another lossy video pass, encodes the 24-bit PCM
master once to AAC, creates seven chapter marks, and decodes the final file
to check timestamps, boundaries, audio length, loudness and peaks. Keep the
resulting JSON and `CREDITS.txt` with the film. This verification makes no
decision on release of the physical machine.

The [offline 3D inspector](inspect/) replays the 216 Blender poses, retaining every catalogue entry.

Run the independent [decoded picture comparison](pictureqa/) after assembly.
It checks Y, U and V in order against every original graded segment and flags
possible visual defects separately. It also detects an incorrect splice whose
duration, stream properties and chapter positions still match the contract.

```bash
python3.11 -B pictureqa/pictureqa.py "$ROOT/out/cut" --final "$DEST/Gravite.mp4" --report "$DEST/pictures.json"
```

The [audio comparison](audioqa/) uses the original WAV and its journal.
It checks both channels on the film clock, at each cut and in overlapping
windows. The independent [codec rehearsal](audioqa/rehearsal.json) includes
a shifted channel, a local timing error and a dropout. The comparison
does not rate the artistic synchronisation of the source recording.

```bash
python3.11 -B audioqa/audioqa.py "$WAV" "$DEST/Gravite.mp4" \
    --journal "$JOURNAL" --report "$DEST/audio.json"
```

### Optional offline player

[Projection](projection/README.md) builds a local French HTML companion.
Its chapter times, shot notes and thumbnails come from this edition.
Place it next to `GYRA-Mk3-Gravite.mp4` or select the file in the page.
The `--poster` option shows the workshop still until the first play
gesture. It leaves the opening fade and all encoded frames intact.
The independent D41 route is available in its [map reader](../../../../autonomy/tools/route/README.md).

### Distributed postproduction

The [Cycles layer protocol](layers/README.md) defines independent volume
renders for four campus scenes, their GPU controls, and the final receipt
check. The local [FFmpeg 7 launcher](ffmpeg7/README.md) preserves the
specified BT.709 signalling on the grading host. The final conform reads
the original frame receipts and the replacement volume receipts for
`rolling` and `zebra`. The [retake measurements](layers/RERENDER.md)
explain the crossing discrepancy and the independent reference. The
camera poses, beauty frames, timing and original limits are preserved.

### Released programme

[The handoff](../../../../handoff/film_edition.md#delivered-film) records the
published hashes and the checks on the final edit. To reconstruct the
master player from the delivered HTML, its own JPEGs and the film
receipts, use [projection/rebuild.py](projection/README.md#reproduire-le-lecteur-du-master).
