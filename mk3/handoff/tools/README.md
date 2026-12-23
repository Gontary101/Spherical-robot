# Tools for the shared machines

## Independent CPU calculations from a new machine

Install the official `google-colab-cli` (tested locally with 0.8.1), then authorize it with
`colab usage`. Check the balance and `colab sessions` before allocating a machine.
`colab.sh` now calls the CLI on PATH or the executable specified by `COLAB_BIN`.
The historical queue scripts below refer to a separate scratch directory and are not needed for these jobs.

From the repository root, run one command per high-memory CPU runtime. The commit must be on GitHub.
Use a different log file for each concurrent job and keep the original exit status.

```bash
set -o pipefail
rev=$(git rev-parse HEAD)
job=room   # room, front, rear, frame, finer or ring
mk3/handoff/tools/colab.sh run --high-mem --timeout 7200 mk3/handoff/tools/colab_cad.py "$rev" "$job" 2>&1 | tee "../$rev-$job.log"
```

The runtime fetches the CAD sources and the common kernel at that revision. Only console output
returns. `--timeout` is the maximum silence in seconds. By default the CLI requests shutdown when
the job finishes. Check `colab sessions` afterwards and stop only the runtime created for that job if
shutdown failed. An interrupted or incomplete calculation is inconclusive. These are isolated simulation
checks. A release still needs the entire [freeze](../freeze.md) on one commit and physical tests remain open.

## Historical queues

Here: `slot.sh` renders, `work.sh` Blender without rendering, `big.sh` large calculations, `room.sh` waits for memory. Rented: `cpu.sh` processors, `gpu.sh` graphics card, one queue each. The first lines of every script say how it is called.
`LANE=build gpu.sh run ...` goes into a second line beside the render queue: work of the processor on the rented machine (building the town, checks, textures) while the card renders for somebody else. `gpu.sh sync` overwrites everything in that name's folder with the state here, `dressing.json` too.

## A new graphics card, from empty to ready
```bash
colab new -s speed --gpu L4          # colab.sh has the full path; a card that nobody uses for 20 minutes is given back (idle.sh)
bare.sh speed ready                  # Blender, town, workshop; 2 to 4 minutes; prints MACHINE READY
```
Then `/content/scenes/campus_j8.blend`, `/content/scenes/workshop_294d63b0.blend` and `/content/bpyenv/bin/python` are there. `bare.sh speed` without "ready" also renders three test pictures. The script lies beside `gpu.sh` in the shared scratch folder `env/`; this copy is the same. The archive `env/pack/` is not in the repository.
- New town or new workshop: put both files into one folder, `bare.sh pack <folder>`, enter the checksums in `demo/film/scenes.json`. `bare.sh` refuses to send scenes that are not named there. A scene on trial, for test pictures only: `PACK=<folder with its archive> bare.sh <machine> ready`; the film refuses it.
- Another card or driver: after the first town frame and the first workshop frame, `bare.sh keep speed` fetches the programs that the card has built. The next machine of that kind gets them.

## What a frame costs (23 December 2026, 1920x1080)
| | T4, 1.32 units an hour | L4, 2.73 units an hour |
|---|---|---|
| kerb view, 192 samples, first frame | 75.1 s | 26.9 s |
| the following frames | 61.1, 62.6 s | 22.8, 23.2 s |
| graphics memory | 4.5 GB | 5.2 GB |
| units for 100 such frames | 2.27 | 1.74 |
| workshop, film frame home 108, 64 samples | 19.3 s | 7.6 s |

The T4's numbers are from town J5, the L4's from J6. Kerb view: town without robot, people and wind; a film frame needs about 10 s more preparation (T4). An L4 pays when it needs less than 0.48 of the T4's time.

| from empty machine to ready | first way | now |
|---|---|---|
| sending town and workshop | 418 s (1.4 GB, unpacked size) | 110 to 135 s (625 MB, compressed) |
| installing Blender | 6 s, beside it | 6 s, beside it |
| building the programs for the first workshop frame | 245 s | 0.4 s (stored programs, sent along; same card and driver only) |
