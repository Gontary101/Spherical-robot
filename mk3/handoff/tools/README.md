# Mk3 handoff tools

The [freeze procedure](../freeze.md) and [film tools](../../demo/film/paths.py) can run locally without these remote wrappers. The local `freeze_shards.py DESTINATION SOURCE...` checks trusted work directories from the same commit, then assembles their completed steps in a new directory. Only [freeze.py](../../cad/freeze.py) issues a verdict and copies a release.

## Optional remote queues

`cpu.sh`, `gpu.sh` and `freeze_remote.sh` use **existing** Colab sessions. They require Bash on Linux, Git, Python 3, GNU core utilities, tar, gzip and flock. Keep `queue_env.sh` and `colab.sh` alongside them in the checkout. The former locates the repository. The latter runs the official `google-colab-cli` executable on PATH or the one named by `COLAB_BIN`. Set `COLAB` to override the wrapper, as in the film tools.

Check authorization, balance and active sessions before using a runtime. Remote calls can consume units. The queues may restart a kernel after a connection failure. Interrupting a local process can leave its job running remotely.

Set `SCRATCH` to a private absolute directory outside the checkout. Use the same directory for all callers sharing a queue. The following local setup makes no remote calls.

```bash
export SCRATCH="$HOME/.cache/gyra/queues"
mkdir -p -m 700 "$SCRATCH"
```

Locks, session selection and partial CPU results are under `$SCRATCH/env`. Reuse state only with the same set of runtimes. Session names default to `CPU_SESSION=sim`, `GPU_SESSION=speed` and `CPU_SESSION=cad` for the remote freeze. Set them explicitly for other sessions. The special `CPU_SESSION=any` can contact **all three**. The shared CPU lanes on `speed` require a prepared environment and a positive lane count in `env/lanes.speed`.

| Tool | Interface |
| --- | --- |
| `cpu.sh` | `sync NAME [FOLDER...]`, `run NAME CORES COMMAND`, `get NAME PATH LOCAL`, `jobs` |
| `gpu.sh` | `sync NAME`, `run NAME COMMAND`, `get NAME PATH LOCAL`, `usage` |
| `freeze_remote.sh` | `COMMIT [CORES [FREEZE_OPTIONS...]]` with results in `$SCRATCH/freeze/<short-commit>.back/frz` |

Pass the command as one argument and choose 2, 4, 6 or 8 CPU cores. Read each script header for queue and timeout details. Sync copies tracked and non-ignored untracked files from the selected folders, excluding the optional town archive. Review local files before uploading. Sync overwrites matching files but leaves deleted ones on the runtime. Use a fresh name after deletions. The queues expect prepared dependencies. For GPU setup see [render.py](../../demo/film/render.py) and its `--pack` option.

## Independent CAD diagnostics

`colab_cad.py` is a separate high-memory CPU entry point. The CLI's `run` command allocates a runtime. Supply a full published commit ID and one of `room`, `front`, `rear`, `frame`, `finer` or `ring`. The runtime fetches the sources and `cad_setup.sh` from that commit. The latter installs packages **inside the runtime**. Only console output returns. Retain the exit status and separate logs. Verify session shutdown afterwards. An incomplete run is inconclusive, and individual checks cannot establish release readiness.

## Historical tools

The former local capacity queues, automatic idle watcher, environment uploader, scene provisioning scripts and one-off benchmark launcher depended on the original machines. Their sources remain in Git at `b0fda62`. The film's own [up.sh](../../demo/film/up.sh) still handles large file transfers.
