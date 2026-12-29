# Mk3 autonomy tools

Use [the navigation benchmark](../BENCHMARK.md) for a new evaluation and
[play.py](../play.py) for campus missions. The default controller and plant
are in [control](../../control/) and [sim](../../sim/). The tools below
support specific checks or replays.

| Task | Entry points |
|---|---|
| Inspect individual episodes and maps | `quick.py`, `repeattest.py`, `mapdump.py`, `playdbg.py` |
| Check edges, ramps, floors and stairs | `edgetest.py`, `slopetest.py`, `floortest.py`, `stairmap.py` |
| Check pedestrians and tracking | `peopletest.py`, `walktest.py`, `tracktest.py` |
| Prepare and inspect localisation data | `drive.py`, `scans.py`, `scancheck.py`, [SLAM](../../slam/README.md) |
| Package and audit campus recordings | `campus_bundle.py`, `campus_round.py`, `campus_report.py`, `cutrec.py` |
| Inspect the D41 simulation | [Route viewer and its required data](route/README.md) |

Read each script’s opening notes before use. Some are diagnostics that run
as soon as they are invoked. The campus and descent replay scripts require
the original packages, checkpoint files and matching hashes. Keep each
replay in a separate directory.

## Reproducing earlier results

The snapshots have distinct consumers. `c6` supports stair and recognition
replays. `c7` supplies the recovery study. `c6_guided`, `daily_guided`,
`rolling` and `getup` preserve the controllers and models used by specific
film takes. Use the revision and inputs named in each study. A new run
cannot certify an earlier recording.

The [earlier study tree](../../README.md#recover-earlier-work) at `b0fda62`
holds the older controller candidates, frozen navigation bundles and retired
launch scripts. In a full clone, inspect the index without checking them out.

```sh
git show b0fda62:mk3/autonomy/tools/frozen/LIST
```

The list pairs each bundle with its original commit and controller.
Historical recordings or external inputs may still be required.
