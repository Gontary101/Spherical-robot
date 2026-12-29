# Gravité · GYRA Mk3

![Transparent view of the simulated wheel, frame and deployed arm](images/cutaway.jpg)

**Engineering simulation film** · 22 shots · 7 chapters · 3,043 frames · 1920 × 1080 at 24 fps · 2 min 6.79 s · 48 kHz stereo

The camera follows the build from the workshop to the campus. The cut includes deployment, mapping, pedestrians, balanced rolling with the arms up, a ramp, the last three rises of a seven-step flight, impact, recovery and cooperative guide following. The studio demonstrations use assembly kinematics. The motion clips come from selected trials with different controllers and mass tables.

## Watch and verify

The [delivery record](../handoff/film_edition.md#delivered-film) lists filenames, byte counts and SHA-256 digests for the master, projection copy, subtitles, images and audit archives. Media files are delivered separately.

- Open `GYRA-Mk3-Gravite.html` beside `GYRA-Mk3-Gravite.mp4` for the chapter player with French and English captions.
- Extract `GYRA-Gravite-Projection.zip` for the smaller self-contained presentation.
- Follow the [player instructions](film/tools/cinema/projection/) to verify the delivered HTML. [Picture checks](film/tools/cinema/pictureqa/), [audio checks](film/tools/cinema/audioqa/) and [subtitles](film/tools/cinema/subtitles/) have separate records.

The two repository stills come from the HD set of `GYRA-Gravite-Images.zip`. [The trial record](../evidence/motion/) covers full runs and failures outside the edit.

## Reproduce the work

| Task | Inputs and instructions |
|---|---|
| Identify the final cut | [Edition record](../handoff/film_edition.md) · [Production manifest](film/tools/cinema/edition.json) |
| Inspect the robot animation | [Studio sources and assembly checks](film/tools/cinema/) · [Shot preparation](film/tools/cinema/extract/) |
| Restore the Blender town | [Optional J8 scene](world/scene/) · [Scans and licences](world/ASSETS.md) |
| Revisit a campus simulation | [Mission guide](../README.md) · [Campus model](campus.py) · [Recorder](record.py) |
| Rebuild the film | [Production workflow](film/tools/cinema/README.md) · [Asset requirements](film/ASSETS.md) |

Use the production revision specified by the edition for an exact rebuild. The 14 original takes, exported robot, workshop, some actor assets and final audio are external inputs. The earlier 12-take draft cannot supply those recordings. The animation demonstrates selected simulated behaviour. [Open engineering issues](../../HANDOFF.md) remain separate from delivery checks.
