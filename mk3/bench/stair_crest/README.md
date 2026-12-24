# Rebuilding the crest21C stair experiment

This is a simulation candidate for the surveyed seven-step flight. The builder
starts a private copy of the C6 reference with
`stair_transfer.build(directory, reference=True)`. The frozen controller,
its model and the separate support experiment remain untouched.

From the repository root, using the benchmark Python environment and GNU patch,
choose a new or empty destination.

```sh
python mk3/bench/stair_crest/build.py /tmp/crest21
python mk3/bench/stair_crest/build.py --verify /tmp/crest21
python mk3/bench/stair_crest/test_crest.py
```

The Python entry points are `build(directory)` and `verify(directory)` in
`stair_crest.build` with `mk3/bench` on the module path. Both return the bench
directory. The SHA-256 values in `manifest.json` cover the reference files,
the generated unified diff and each new or changed file. Verification checks
the resulting set, allowing additional run logs. Input drift or an unexpected
patch result aborts the build before publication.

## What changes

* `ctl.py` and `ctlb.py` contain the survey, support, landing and crest control
  changes. The large numeric trajectory in `profile.json` expands at
  `@PROFILE@`. The `@SPACE@` marker restores exact whitespace in the diff.
  The exported `crest.patch` applies to a fresh reference with
  `patch --fuzz=0 -p1 < crest.patch`.
* `roll.py` and `stairs.py` allocate 114 memory slots, preserving the existing
  estimator slice `[96:110]`. The campaign used the rollout entry point.
  The live wrapper has the same buffer size for compatibility.
* `fast.py` and `roll.py` record contact details. The guided simulation accounts
  for the raised mast once and transforms the loaded inertia into principal
  axes. The C6 bench scorer `cl.py` and its acceptance limits are unchanged.
* The builder separately copies `mk3/bench/stair_guided_mass.json` to
  `mass_properties.json`. To use the guided model from the generated directory,
  set `roll.M.MASS = roll.M.load_masses("mass_properties.json")` **before**
  constructing `roll.Flight`. The unladen mass is 35.5804 kg. The historical
  comparison uses the archived masses and `flight.legacy = True` before sampling.

The tests rebuild and independently apply the diff, detect changed files,
check the payload inertia and exercise controller predicates in a fresh
interpreter with JIT disabled. Campaign jobs, random draws and aggregate results
belong to the separate evaluator. Matching sources establish reproducibility
of the candidate, leaving physical acceptance to full trajectory tests.
