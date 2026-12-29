# Running GYRA Mk3

[Project](../README.md) · [Next engineering steps](../HANDOFF.md) · [Evidence and study index](handoff/)

## Environment

Run commands from the **repository root**. Use Linux and Python 3.13. The reference runs used Python 3.13.5. The navigation workers use POSIX `fork`. The rendering environment uses a separate Python with Blender 5.0.1.

```sh
uv venv --python 3.13 .venv
uv pip install --python .venv/bin/python -r mk3/requirements.txt
. .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python mk3/current.py check
```

If you only want the recorded results, these checks use the Python standard library and need no simulation packages.

```sh
python3 mk3/evidence/mechanics/check.py
python3 mk3/evidence/motion/check.py
```

Both verify stored data. Add the source archives as described in the [mechanical](evidence/mechanics/) and [motion](evidence/motion/) notes to check their provenance.

## Select the right inertias

Use [current.py](current.py) for new navigation work. Each invocation verifies the [35.686142 kg CAD export](evidence/mechanics/mass_properties.json) and the simulator source, then creates a temporary controller snapshot using the [same conversion](bench/stair_take/compare_inertias.py) as the stair comparison. The simulator and controller share the updated per-body masses, centres and inertia tensors. The check rejects unexpected input hashes. If the design changes, export and review a new baseline before replacing those references.

```sh
# One short navigation example. A kinematic test is useful for planning only.
python mk3/current.py bench --only clutter --seed0 0 --episodes 1 --procs 1 --kin

# One second of the full-physics campus mission, deliberately cut short.
python mk3/current.py play no_stairs --full --until 1 --out mk3/out/start.json
```

A truncated mission reports `finished: false`. Omit `--until 1` for the whole mission. Without `--full`, `play` runs the kinematic surrogate. Use the original workflow and revision for saved trials. The current launcher accepts only fresh starts. Use `python mk3/current.py play --help` and the [benchmark protocol](autonomy/BENCHMARK.md) for other cases. Record the Git commit, simulator digest, CPU, dependencies, seed, options and raw outputs together. Use fresh output names for each run.

Invoking [play.py](autonomy/play.py) or [bench.py](autonomy/bench.py) directly without a snapshot loads the **35.580425 kg guided table** from [model.py](sim/model.py). This source is locked by earlier film and recovery experiments. Reproducing a take requires its own historical revision, controller and inputs. See [retained snapshots](autonomy/tools/) and [the film record](handoff/film_edition.md). A new run has its own identity, even when it uses the same scene.

## Rebuild the design

[spec.py](spec.py) defines dimensions in millimetres. The axle centre is the origin. Positive x points forward, y left and z up. The simulator uses metres. On Debian or Ubuntu, see the native library list in [requirements.txt](requirements.txt) for OpenGL, Gmsh, CalculiX and PDF utilities. CalculiX is needed for the finite-element studies.

```sh
python mk3/cad/assemble.py
python mk3/cad/to_sim.py
```

The first command writes `parts.json`, `joints.json` and `cad_masses.json` in `mk3/out/`. The second rebuilds the assembly, writes `mass_properties.json` in simulator coordinates and compares it with the original guided table under the existing tolerances. Sub-microgram floating-point variations can change an export's checksum. Keep the exact archived JSON for controlled replays.

The [CAD contract](cad/README.md) explains the parts, joints and modelling assumptions. To regenerate wheel studies use `python mk3/cad/wheel.py`. Local outputs and release bundles are ignored. The tracked [pad deformation table](out/pad_on_edge.json) is a film input. Changes to that table require separate review. No manufacturing package has been approved.

## Recover earlier work

Use a full clone of `main` for historical replays. In a shallow clone run `git fetch --unshallow --no-tags origin` once, or fetch just the revision shown in the [scene](demo/world/scene/) or [stairs](bench/stair_take/INERTIAS.md#repetition-from-the-repository-root) instructions. Normal missions require only the current checkout.

The study records retain their original revision names. The following commits on `main` have identical files. The scene, stair and campus tools select their inputs by Git tree ID so replay does not depend on branch names or archive tags.

| Input | Study record | Equivalent on `main` |
|---|---|---|
| Film geometry | `854c76f` | `72319f5` |
| Corrected mass inventory | `b30959c` | `54a2d22` |
| Film sources and [35B](stairs/) | `242e07e` | `ef4e9f8` |
| Contact baseline | `6ba72d2` | `2570b95` |
| Campus analysis kit | `fe0eebe` | `344a0b9` |
| Rolling and recovery recordings | `a4e7b93` | `7ea8b65` |
| Recognition study dependencies | `ca676c6` | `e42ad29` |
| J8 source parts and study inputs | `d8367a4` | `b0fda62` |

For a separate film source directory, run the following from the repository root. Follow the [production instructions](demo/film/tools/cinema/) for the recordings and other external assets.

```sh
git worktree add --detach ../gyra-film ef4e9f8884c524935d52e3249b9ee3cea5057d8e
```
