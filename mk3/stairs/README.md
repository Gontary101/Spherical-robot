# Mk3 stairs

**Simulation only.** For the surveyed campus ascent, use the [35B replay
instructions](../bench/stair_take/INERTIAS.md#repetition-from-the-repository-root).
The [replay script](../bench/stair_take/compare_inertias.py) extracts Git
tree `2c943b2` from `ef4e9f8` (original study `242e07e`), builds revision 35
and runs seed 33001. From the repository root, set `W` to a new work
directory and `TABLE=mk3/evidence/mechanics/mass_properties.json` for the
separate corrected-inertia trial. The film uses the original 35.5804 kg
simulation from 19 to 29 seconds. Both runs completed seven risers, but
the corrected run lost all contact for 4 ms on riser four.
[Motion evidence and limitations](../evidence/motion/README.md#guided-stairs).

## Why the frozen files remain

* [next/](next/) supplies the controller, tables, wrappers and tests for
  [transfer](../bench/stair_transfer.py) and [crest](../bench/stair_crest/build.py).
  The [revision builder](../bench/stair_crest/travel/build_travel.py) applies
  patches in isolation. Keep these sources and [C6](../autonomy/tools/c6/)
  unchanged. The older town recorder and the default revision of the builder
  are unsuitable for reproducing the film.
* [proof33](next/proof33/) records an earlier campaign. Of 500 starts, 495
  reached the top and one fell. This failed the zero-fall rule. See the
  [historical notes](../handoff/stairs.md) for the original protocol and
  [follow-up](../bench/stair_crest/travel/FOLLOWUP.md) for later trials.
* The early top-level controller used the wrong centre of mass. Its scripts,
  matching test and diagnostics remain together under `mk3/stairs/` at
  `b0fda62`. Retained here are
  the [early log](proof/13000.txt), parameter tables, their converter
  `mkpar.py` and the tyre recording reader `tyrec.py`. The top-level tables
  include a fallback for the frozen test. Treat the early log as historical.
