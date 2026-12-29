# Independent Cycles volume passes for Gravité

The workshop, ramp and stair shots use their original render and edit paths. Four
campus shots can distribute their participating-media work across two machines.
The beauty pass stays at 1920 × 1080 with the registered adaptive sampling,
motion blur and camera. Each due volume is a **new Cycles render** of that
camera, with linear depth and volume-direct radiance. There is no generated
2D fog or interpolation beyond the compositor's original cadence.

The execution adapter in `atmosphere.py` is specific to the original isolated
Colab tree under `/content/rescue47_finish52`. The control and comparison tools
can be used offline. The fixed edition digest is
`4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e`.
Run all preflight checks from the [production guide](../README.md) first.

| Shot | Full frames | Volume frames | Fixed comparison indices |
|---|---:|---:|---|
| desk | 149 | 149 | 0, 1, 100 |
| lane | 144 | 73 | 0, 2, 94 |
| rolling | 384 | 178 | 0, 2, 278 |
| zebra | 192 | 97 | 0, 2, 130 |

The schedule contains 497 layers. The original acquisition assigned 496 to the CPU. Cycles on
the beauty GPU renders the final `rolling` layer at index 354 directly.
The three control samples for each shot are extra renders. The older consumer
from d0b7796 is accepted only for `lane` and `desk`, which were already
running with the same settings and CPU assignments.

At index 354 the angular weight for the square falls to 6.444 × 10⁻⁶.
The scattering density is 7.089 × 10⁻⁹ m⁻¹. The reference CPU EXR contains
269,755 nonzero depths and a zero direct-light channel in half precision.
The CPU producer rejects that channel. Retain the reference separately as
`f0354.ref.exr` with its original digest. Do not assign a CPU receipt for it.
The GPU renders the depth and volume with the original camera, seed and
sample count. At 355 the angular weight reaches zero and no layer is due.

For the final edit, see the [volume replacement and verification guide](RERENDER.md).
It covers the rejected first passes on *rolling* and *zebra*, the
separate receipts for the new render and the independent higher-sample
comparison on *zebra*.

## Procedure

1. Place `atmosphere.py` and `cadence.json` in one immediate child of the
   isolated worker tree. Its `root` points to the production staging tree,
   `program` holds the cinema tools and `worlds` holds the registered scenes.
   The owner marker and hashes must match. Run the producer with the worker's
   Blender 5.0.1 Python, once per shot. It uses eight CPU threads, 10 samples,
   full scenery, a 960 × 540 volume layer and 100 m depth. It recomputes the
   camera and actors for each due frame. On restart it checks the recipe and
   completed EXR fingerprints before continuing. Never transfer incomplete
   frames to the renderer.
2. Transfer the header, metadata and exactly the completed pairs enumerated
   by `cpu_due(SHOT)` under `root/out/raw/atmosphere/SHOT` as regular files to
   the corresponding location on the beauty worker. Inventory and
   checksums are checked again there. Preserve the CPU manifest as
   `SHOT.render.json`. Its keys are `meta` (preflight), `layers` (the complete
   job header), `recipe` (SHA-256 of that header's canonical bytes), `count`
   and `items` (the ordered array of all `.air` receipts).
3. Launch `combine.py` immediately before the registered render script in the
   GPU Python command. Its arguments are exactly that script name and its
   usual arguments. It checks the unmodified shot program, scene, camera,
   clock, room list, motion sample, seed, frame and hashes. The maximum absolute
   transform difference is 2 × 10⁻⁶ and the optical tolerance is 10⁻⁵. A
   comparison frame also renders the GPU volume from scratch. Source and
   destination must be on the same filesystem for the final hard link.
   Interrupted jobs re-enter through the original receipt checks. A partial
   scene directory or an orphan layer requires inspection before a restart.
4. Save the original beauty images, receipts and attached CPU layers under
   `ROOT/out/raw/cinema/SHOT`. Save `out/raw/layer-audit/SHOT` separately. It
   contains a JSON record at each CPU volume sample and three GPU EXRs.
   The standard frame receipt records the native GPU volume at 354.
   The raw comparison uses identical beauty pixels and the actual mist
   attenuation, exposure, grade and grain. The comparison is made before
   titles or video compression.
5. The receipt archive `SHOT.witnesses.json` has the ordered `images` and an
   `archive` record with `shot`, `files`, `sha`, `consumer` and `witnesses`.
   The archive digest is taken over the transport tar of records and control
   EXRs. Run the checks below. Retain the three JSON reports independently
   of temporary HDR files. For `rolling`, also retain the supplementary
   `rolling.fade.json` report. Before releasing the EXRs, export `ROOT`,
   `CAMPUS` and `WORKSHOP` and run the fade check with the production
   Blender Python. It compares the final composites at 353 and 354 with
   both candidate layers. Run the final reconciliation before assembly.

```sh
python audit.py ROOT SHOT PATH_TO_CONTROL_DIRECTORY SHOT.render.json SHOT.audit.json
"$BPY" -B check_fade.py f0354.ref.exr "$ROOT/out/raw/cinema/rolling/f0354_mist.exr" > rolling.fade.json
python seal.py CUT_DIRECTORY REPORT_DIRECTORY
python -m unittest -v test_combine test_seal test_native
```

The raw audit requires the verified compositor environment. The final
reconciliation only uses the Python standard library. The latter independently
checks the 497 layer assignments, the 12 fixed measurements, the zone and
temporal coverage, the actual values against the frozen limits, the program
identities and the final clip receipts. It is not a substitute for measuring
the raw frames.

## Limits and interpretation

Evaluate the whole 1920 × 1080 frame and the 960 × 540 centre separately.
The frozen rules in `limits.json` require luma SSIM ≥ 0.995, mean CIEDE2000
≤ 0.6, 95th percentile ≤ 1.5 and 99th percentile ≤ 3. The first two measured
volume samples in each shot also test the difference between successive
luma errors, RMS ≤ 1.5 and 99th percentile ≤ 5 on the 8-bit scale. The
colour metric decodes sRGB to a D65 reference, with CIEDE2000 formula checks.
SSIM uses an 11 × 11 Gaussian, σ = 1.5. Image strips keep the Gaussian halo.
No crop omits the periphery from the full-frame calculation.

Passing establishes the specified agreement on these twelve pairs. It cannot
establish perfect equivalence at every frame or physical accuracy of the real
atmosphere. Any failure blocks that distributed shot. Retain the failing
measurements and inspect the source, pose, illumination and camera timing
before rerendering.
