# Historical verification of 6cbfab2

These results belong to the 35.458 kg assembly. See [the current baseline](../evidence/mechanics/) and [delivered film](film_edition.md).

## At the time of this study
- 23 December 2026. **CAD and simulation only. Nothing has been built or measured. No design freeze or final film release.** This note supersedes the older release assumptions.
- Assembly at `6cbfab2` weighs 35.4580 kg stowed. The old working body's inertia missed the 3% tolerance. `sim/model.py` now uses `cad 6cbfab2 35.458`. The c6 and c7 snapshots retain their historical models. Earlier scores apply to those versions only.
- **Mechanical release blocked.** `mk3/handoff/load_path.md` records the front deck and right plate failures and the rim strain of 4.52% against 2.50% allowed. The common-area LC5 deck factors are 1.027 nominal and 0.960 locally refined against 1.50 required. The full front and rear envelopes, loaded wheel clearances, frame and coupled landing need current evidence.
- In the low-level recovery scene, 99° hit a bollard, 100° and 101° missed the 8 s window. At 100° drive resumed at 8.25 s in a separate trace. The scene assumes free space. Before filming recovery use mapped obstacle clearances from the autonomy stack.
- Existing film archives lack the required force summaries. Revalidate the controllers on the matching model before recording again. Keep the historical snapshots and never promote diagnostic recordings.
- The previous stairs proof still missed its target (one fall in 500). No new proof seeds used here. See the calculations and commands in `mk3/handoff/verification.md`.

## Scope and reproducibility

The geometry comes from `6cbfab2b843a03d8201f134560c01485b715029b`. The code for this verification is at `5e665f7` on this branch. Python 3.13.5, packages in `mk3/requirements.txt`, AMD EPYC 9V74, four CPUs, 16 GiB memory. The independent calculations used the Cloud CPU. Results can vary with CPU type. The following are engineering checks and deterministic sensitivity cases. They give no estimate of a field failure rate.

### Mass and moments

The build returned 1,246 parts, 458 screwed joints and centre of mass (0.034, 2.006, −20.680) mm from the axle. The owner allows 36.2 kg as built. The load cases currently use 35.7 kg empty and 39.7 kg with payload. If the empty mass exceeds 35.7 kg, repeat the strength analysis for the heavier load before accepting it.

| Stowed quantity | Old working model | Rebuilt CAD | Absolute difference or relative error |
|---|---:|---:|---:|
| Total mass, kg | 35.518 | 35.458 | 0.060 kg |
| Centre z, mm | −20.975 | −20.680 | 0.294 mm before display rounding |
| Body Ixx, kg m² | 0.407 | 0.401 | 1.4% |
| Body Iyy, kg m² | 0.626 | 0.602 | 3.9% |
| Body Izz, kg m² | 0.457 | 0.435 | 4.8% |

For the body including the stowed mast, compare rotational energy at any fixed angular velocity. If C and S are the CAD and simulation tensors about their respective centres, the energy ratio is
`(uᵀ C u) / (uᵀ S u)`. Substituting `v = S^(1/2) u` gives a symmetric Rayleigh quotient. Its extreme values are the smallest and largest generalized eigenvalues of `C u = λ S u`. The largest absolute deviation from one bounds the error over **all** axes. Checking three diagonal entries alone misses products of inertia. The previous worst axis was approximately (−0.06324, 0.07034, 0.99552), with 4.8% error.

The new table passes the existing CAD tolerances. An independent check of the compiled MuJoCo model gave 35.458 kg, centre (0.0328, 2.0085, −20.6816) mm and a worst relative body inertia error of 0.000111% or less against the exported tensor. This checks unit conversion, orientation and rounding. The rear omni wheels still use simplified spherical inertias and the raised mast changes the model's centre without recomputing its full inertia. Contact stiffness, friction and strength have no hardware calibration.

### Mechanical checks

The numerical runs on two 50 GiB CPU Colab machines and the Cloud are documented in [the load path report](load_path.md). The Cloud reconstruction on `b7a5db0` matched 35.4580 kg. Full geometry checks reported zero nominal interferences, faulty joints, floating pieces, envelope or meshing problems. Seventeen simulated maintenance jobs completed without a reported problem. These checks cover nominal CAD geometry and motion. The initial eight-step run correctly reported 19 unrun steps. The unloaded kinematic sweep passed the code's distinct motion and running-fit criteria. The detent to rim gap is bounded below by 1.09 mm near 28.7°. Running fits use smaller allowances, including 0.68 mm reported for the right shaft to snout against the project's 0.30 mm running-fit threshold. These are nominal dimensions with meshing errors deducted. Manufacturing tolerances and loads can consume them.

The table below describes the earlier, separate component checks. The earlier arm count is superseded by the 110 checks and exclusions in the load path report.

| Local calculation | Outcome | Limitation |
|---|---|---|
| `calc_wheel.py` | 111 checks, zero below minimum | Two drop margins round to 1.01. No allowance inferred for manufacturing variation. |
| `calc_arm.py` | 105 checks on stale inputs, superseded | Uses the committed `tilt.json` and `land.json`. Repeat with the final plate results. |
| `calc_body.py` | 59 checks and 44 wires, zero below minimum | At 40 °C in still air and 25 W sustained, housing air 69.8 / 70 °C and junction 98.7 / 99 °C. These differences are too small to establish thermal robustness. |
| `wheel_fe.py` | Pinched cylinder 1.8203e−5 against 1.8248e−5 | A numerical benchmark of the shell model. |
| `calc_ring.py` | First three modes 71, 105, 115 Hz. Rear clearance 1.80 mm at rest. Lip strain 2.4983% against 2.50% allowed. | 137,133 nodes. The ratio of allowable to predicted strain is only 1.00066. |

The printed rim passed all four calculation criteria at `6cbfab2`. In the simulated fall onto both wheels with the rim facing down, 6 cm passed and 7 cm exceeded the 2.5% limit (2.7% with sticking contact). This brackets the first exceedance in the sampled cases. It gives no general drop rating for the robot. The lip's margin on contact with a turning wheel is smaller than the uncertainty one should expect from a printed part. Check material variability and mesh convergence before relying on it.

In `calc_room.py` the resultant of a radial normal passes through the sphere centre, so its moment there must vanish. The bearing reaction now uses the actual radius at the load. A rigid axial translation remains axial as the wheel turns. A failed contact solve invalidates the load case. Synthetic checks also compare the batched and individual solves. **No full loaded clearance result follows from these tests.**

In `freeze.py`, use a fresh work directory. The current scheduler has 28 steps counting the build. Rerunning a prerequisite invalidates dependent passes. Input files and evidence are fingerprinted, and incomplete or changed evidence, a working-tree rehearsal, or a mass beyond the analysis basis prevents release. Standalone results cannot be combined into a freeze. Only copy a successful run. Review every unexpected line and all low margins.

### Recordings and sensitivity

A clean checkout used to lose the shot-specific controller before recordings existed. Read the shot plan first. Use c6 for driving and c7 for recovery. For diagnostics only, pass the CAD mass export to the snapshot's own simulation. No controller, threshold or trajectory was tuned. The release height is the free side of the wheel contact bracket, within 0.1 µm of first touch in the collision model. A separate test checks the support function of the actual mesh vertices.

| c7 start | Release height, mm | Drive by 8 s | Peak wheel force at 100 Hz, N | Result |
|---|---:|---|---:|---|
| 99° | 314.6645 | 6.33 s | 1,274.1 | Belly against bollard1 from 3.090 to 3.158 s, maximum model overlap 3.49 mm |
| 100° | 314.6781 | No | 1,635.6 | Still unfolding |
| 101° | 314.5957 | No | 2,041.5 | Still unfolding |

The additional 12 s trace at 100° returned to drive at 8.25 s. It does not repair the 8 s result. All three are low-level tests under the historical open-space assumption. The scenario gives no obstacle map to c7. The bollard is at (3.55, −8.00) m, the axle starts at (5.00, −8.60) m. A real recovery demonstration requires current clearance data including the directional distances used by `LowLevel._rescue`. Do not feed the true simulated positions to the controller as a substitute for perception.

With the historical c7 mass table and the original 316.5 mm release, the right wheel exceeded 1,440 N twice (0.028 and 3.488 s, peak 1,515.1 N). That release starts 1.822 mm above first contact. With historical masses and a tangent start, drive resumed at 7.64 s but the body touched the bollard (2.63 mm). These comparisons do not isolate a unique cause of the collision.

| c6 diagnostic | Accepted integration steps | Peak wheel L / R, N at 100 Hz | Result of local take checks |
|---|---:|---:|---|
| Unfold | 3,500 | 676.1 / 673.5 | Drive at 4.11 s |
| Football impact | 4,179 | 617.1 / 804.1 | Remained in drive |
| Ramp | 9,000 | 503.5 / 608.3 | One excursion above the repeated edge threshold of 600 N |

For the football impact, sampling only the end of each 2 ms interval gave 797.4 N on the right wheel. Processing each accepted substep gave 804.1 N with identical recorded body and loose-object poses. Rejected trial steps leave no trace in the filters. Hard contacts with loose objects are approximate in `campus.py`. The recorder retains peaks, counts and crossing times, not a stress history of the frame. The first-order filters use `1 − exp(−2π f Δt)` at 15 and 100 Hz. Counts rearm at 80% of the threshold. A single excursion above 1,440 N is permitted on a wheel, a peak above 2,180 N is not. Full film eligibility includes additional geometry and provenance checks.

### Reproduce from the repository root

Use the environment in [HANDOFF](../../HANDOFF.md). Run each diagnostic separately so an expected failed case cannot hide a crash.

```bash
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
for t in mk3/cad/test_{freeze,room,to_sim}.py mk3/demo/film/test_{loads,side_release}.py
do
    python "$t" || exit 1
done
python mk3/cad/to_sim.py --table
masses="$PWD/mk3/out/mass_properties.json"
GYRA_MK3_MASSES="$masses" python mk3/demo/film/takes.py unfold,push,ramp
python mk3/demo/film/probe_getup.py "$masses"
```

The five test files passed 32 tests. Additional checks passed 14 geometry cases and 41 assembly cases, 43 recognition tests and four SLAM checks. Two more SLAM checks require recorded scans and were omitted. The last command above is expected to exit 1 with all three 8 s cases listed. Failed traces have the suffix `_failed.json` under `mk3/demo/rec/candidate/`. A crash or missing case is inconclusive. The old film archives lack the new load evidence.
