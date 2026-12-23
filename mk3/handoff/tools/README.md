# Tools for the shared machines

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
