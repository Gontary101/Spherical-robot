# Mk3 load paths and numerical evidence

Historical load cases. For the later machined channel and rim, see [the mechanical record](../evidence/mechanics/).

For the later channel and PA12 revisions see the [redesign study](redesign.md).

23 December 2026 on `codex/mk3-verification`. **Simulation only. Nothing has been built or measured. The frame and wheel have open failures.** All figures refer to the unchanged Mk3 geometry at `6cbfab2`. Different calculation models are kept separate. None of the following runs authorises manufacture or a release.

## At the time of this study
- The fixed LC5 front deck case under common-area contact reaches 233.655 MPa on the nominal mesh and 249.988 MPa on the locally refined mesh. The 160 MPa limit is missed. Peak stress changes by 7.0%, above the 5% refinement criterion.
- The opposite bearing changes the load path substantially. Retain the unsupported gate and check the reaction capacity separately. The coupled model is diagnostic.
- The printed rim also misses its 2.50% strain limit. Keep the 4.52% result until the broader search is available. See `mk3/handoff/load_path.md` for the methods and required reruns.

## What failed

On `b7a5db0`, the full front frame model has 662,019 nodes. Only the side plate carrying the actuator has all its detail. The other plate has simplified windows and thickness. Loads are balanced by inertia. The first six cases below deliberately give no credit to the far support. The maximum in each column is over its own sampled load states.

| Front arm case | Deck peak, MPa | Deck yield factor | Right plate peak, MPa | Required factor |
|---|---:|---:|---:|---:|
| LC5 | 293.5 | 0.82 | 168.9 | 1.50 |
| LC7 | 375.1 | 0.64 | 215.2 | 1.50 |
| LC7b | 434.9 | 0.55 | 249.0 | 1.20 |
| Slab A | 301.0 | 0.80 | 173.7 | 1.50 |
| Slab B | 304.4 | 0.79 | 174.3 | 1.50 |
| Slab C | 334.4 | 0.72 | 193.2 | 1.50 |

The assumed yield strengths of the deck and plate are 240 and 276 MPa. The deck needs a material certificate after forming and ageing. The LC5 deck limit is 160 MPa at the required factor. The hot spot is at the flange termination near (150, −56, −85) mm. The LC7 and LC7b plate peaks are near (226, −68, 41) mm. These linear elastic predictions exceed some allowable values and sometimes yield. They cannot establish actual plastic strain, life or fracture.

The 662,055-node wheel clearance run on the same revision found **4.52% absolute principal strain against 2.50% allowed** in the printed PA12 rim, r 239 mm at 157°. Body pitch 255°, contact at |y| 142 mm, total rim force about 42 N. The highest total force in the sweep was 50 N elsewhere. The previous standalone lip check at 2.4983% is a different load. The old selection of total-force, moment and individual-station maxima can miss more damaging combinations. The observed 4.52% is a lower bound on the worst of the sampled cases.

The first run was stopped during the later nonlinear calculation with about 4.5 GiB available on a 50 GiB machine. It returned 143. Its clearance and cold-rim checks are incomplete. Native PARDISO storage outlived successive Newton steps. Revision `6d16b8b` explicitly releases each discarded factorization. Revision `3517789` retains all 480 sampled pressure patterns. Each gets its own unilateral flange contact solution. For the resulting symmetric strain tensor E, max |λᵢ(E)| ≤ ‖E‖F. Only cases bounded below an already observed peak can skip exact eigenvalues. The critical force vector and station order are printed together. Pitch is still sampled every 15°. The check transfers loads from a clamped calculation to a nut-supported model. Recompute the loads after changing the geometry.

## Why the contact model changed

The earlier patch construction fitted a linear nodal pressure on each face independently. Its scalar resultant could only push. Individual **mid-edge** forces could pull, and the two faces could load different physical regions. An audit of the nominal front mesh found negative contributions on 44 of 160 faces. On six, the prescribed centre was outside the convex hull of available mid-edge nodes. A positive distribution on those nodes cannot have that centre. At (149, −81.5) mm in x,z, the negative contributions on the deck summed to 16.25% of the net normal load. This is a discretization diagnostic.

In `57e1816`, a nominal radius 5 mm disk (128-sided polygon) is clipped against both triangulated surfaces. Let Ω be the common area, A its measure, Nᵢ a quadratic face shape function, and p ≥ 0 the total force. The nodal loads on the two faces are

    fᵢ = ± (p/A) ∫Ω Nᵢ dA .

The integral is exact on each straight-sided overlap triangle by the three-edge-midpoint rule. Partition of unity gives total forces ±p, linear reproduction gives the same centre of pressure and zero net couple. Virtual work is p times the mean normal opening. The pressure is nonnegative even where a quadratic corner basis has a negative integral. The contact law enforces the **mean** gap of each patch. Pointwise nonpenetration and patch-size convergence remain open.

All 80 nominal front patches had nonzero area. Minimum area 13.338 mm². The largest centre shift was 2.776 mm. The deck patch above has area 36.822 mm² and centre (147.297, −80.377) mm. This changes local load transfer. Re-evaluate the frame and time-dependent landing before using any earlier margins.

### Replay on the same nominal front mesh

On the common-area model, the five fixed unsupported states still fail. In LC7 and LC7b the two angles are −10° for the deck and +60° for the right plate, motor share 0, wheel y −46 mm, side −1. Only those two angles were replayed for each of these cases. No sweep is implied.

| State | New deck peak, MPa | New deck factor | Deck allowable, MPa | New right plate peak, MPa |
|---|---:|---:|---:|---:|
| LC5 | 233.655 | 1.027 | 160 | not evaluated |
| LC7 | 296.4 | 0.81 | 160 | 215.0 |
| LC7b | 343.4 | 0.70 | 200 | 248.9 |

The change reduces the LC5 deck peak by 20.4%. In LC7 the right plate peak changes by about 0.1%. Moving the contact resultant has little effect on that independent concentration. At the LC5 state the nominal volume of elements with at least one integration point over 160 MPa decreases from 35.54 to 13.85 mm³. That statistic depends on mesh size and is not a plastic volume.

### Mesh sensitivity

The local target size was reduced from 1.20 to 0.75 mm within 16 mm of the front hot spot. The mesh grew from 662,019 to 814,197 nodes. In the initial contact model the LC5 peak increased by 3.35% to 303.330 MPa. In the common-area model the peak moved from (149.54, −56.04, −84.94) to (149.71, −55.07, −85.39) mm.

| Common-area replay | Refined deck, MPa | Change | Refined right plate, MPa |
|---|---:|---:|---:|
| LC5 | 249.988 | +7.0% | not evaluated |
| LC7 | 316.2 | +6.7% | 213.8 |
| LC7b | 366.3 | +6.7% | 247.4 |

The deck peaks change by more than the project's 5% refinement criterion. The direction of the failure is consistent across the two meshes. An accurate peak and a converged plastic zone have not been established. The refinement is local to the deck and cannot establish convergence of the plate stress.

### Isolated fastening trial, rejected

On a clean copy of `6d16b8b`, shift just the four outermost deck screws by changing the two outer x coordinates in `body.DECK_X` from ±138 to ±142 mm. This shortens the in-plane cantilever between the screw and the flange end from 12 to 8 mm without adding parts. Repeat `probe_deck.py` with a separate empty cache. Same nominal element settings, 661,329 nodes, 5 mm contact patch radius. The mesh and the screw exclusion regions move with the geometry.

| Peak in MPa | 138 mm | 142 mm | Limit |
|---|---:|---:|---:|
| Deck LC5 | 233.655 | 211.414 | 160 |
| Deck LC7 | 296.4 | 267.0 | 160 |
| Deck LC7b | 343.4 | 309.2 | 200 |
| Right plate LC7 | 215.0 | 216.1 | 184 |
| Right plate LC7b | 248.9 | 250.2 | 230 |

The nominal LC5 deck peak moves to (149.87, −53.33, −85.62) mm. The apparent 9.5% improvement is comparable to the mesh sensitivity and the design still fails. No credit for the new holes. The reference CAD remains at 138 mm. Before choosing a different joint, investigate supporting the flange against rotation near the actuator and test the independent plate concentration. Check press-nut edge distance, bend clearance, accessibility, fastener loads and the assembled model after any change.

## What a second support could carry

The legacy supported diagnostic at the fixed LC5 state (−50°, motor +1, wheel y −46 mm, side −1) gives 21.94–24.68 MPa in the deck for six stiffness and clearance combinations, compared with 293.498 MPa without support. This calculation approximates the second seat by a scalar compliance and computes the reaction before flange contact. It illustrates the importance of the load path. It cannot certify the bearing or cancel the unsupported failure.

`probe_joint.py` instead solves the contact and the bearing reaction together. Let r be the two transverse components of the reaction on the arm, p the vector of compressive patch forces, x = (r,p), and b the free displacements caused by the external load. B applies equal and opposite reactions, transporting each moment to the actuator reference. A measures their work-conjugate relative displacements. The reduced compliance H = AB includes both seat motions and the cross terms with the flanges. Reciprocity and positive definiteness are checked before solving.

For spacing d = 35 mm, angular stiffness k, angular play α, radial gap g, and r₀ the reaction that balances the moment at the output bearing, the complementary energy in N mm is

    ½ xᵀ H x + bᵀ x + d²/(2k) ‖r − r₀‖² + d α ‖r − r₀‖ + g ‖r‖,    p ≥ 0.

The last two terms are the support functions of circular clearance regions. Their subgradients allow zero reaction in an open gap or zero moment within angular play. Strict convexity gives a unique minimum in this model. For fixed r, solve the patch problem by nonnegative least squares. Check both nonsmooth points explicitly and verify stationarity and complementarity in displacement units. Reject a residual above 10⁻⁷ mm. Force and moment balance are checked separately. Numerical residuals describe the solve only. The bearing stiffness, play, contact assumptions and heat treatment still require physical data.

The 82-coordinate reduction (two reaction components and 80 contact loads) on the nominal mesh had a maximum reciprocity error of 1.88 × 10⁻¹² mm/N. At each of five states, three pairs of stiffness and angular play were crossed with radial gaps of 0 and 0.058 mm. Stiffness in N mm/rad and play in rad were (10¹⁰, 0), (10⁷, 0.003) and (3 × 10⁶, 0.003). All 30 cases met the numerical checks. The largest displacement residual was 5.4 × 10⁻⁸ mm.

| Supported cases | Trunnion reaction, N | Output bearing moment, N m | Max deck, MPa | Max right plate, MPa |
|---|---:|---:|---:|---:|
| LC5 | 480.9–593.0 | 30.40–35.83 | 24.41 | 27.80 |
| LC7 | 633.1–723.7 | 21.69–24.97 | 25.87 | 21.85 |
| LC7b | 738.1–827.3 | 20.44–23.69 | 27.97 | 23.48 |

The same 30 supported configurations ran on the 814,197-node mesh. The largest displacement residual was 1.4 × 10⁻⁸ mm and the reciprocity error was 1.89 × 10⁻¹³ mm/N. The largest deck stresses for LC5, LC7 and LC7b were 25.41, 25.95 and 28.05 MPa respectively. The largest trunnion reaction was 827.2 N. Comparing like with like at the precision of the logs, reactions changed by at most 0.4 N and bearing moments by at most 0.02 N m. Some plate peaks moved by 4.03 MPa. Agreement of global forces cannot certify a local stress.

These 30 configurations on two meshes are conditional static calculations. Other angles, combined clearances, any impact when play closes and failure of the far support are outside this comparison. The trunnion model assumes no axial reaction and elastic plates.

## Independent side plate and reproducibility

Gmsh failed to tetrahedralize the original isolated plate. The solid itself passed the CAD validity check. Revision `32c6fac` uses the common frame mesher. At nominal and finer settings the meshes had 93,205 and 135,008 C3D10 elements, all positive Jacobians. Volume errors were 0.13% and 0.10% against 342,049.33 mm³. Neither figure establishes stress convergence. For a rigid-motion fit u = Bv from nodal displacements v, apply the transpose Bᵀ to the wrench in N and N mm. This preserves virtual work. Previously a pure unit moment generated parasitic force components up to 0.0391 and 0.4998 N respectively. Both are now below 6.2 × 10⁻¹² N.

The isolated plate run at `32c6fac` produced a replacement `tilt.json`. Its eight load definitions include the 90 N lateral case, the three slab cases and LC8. The earlier three-line table used stale LC7 loads, so its 105-check summary was incomplete. A reader now rejects missing or inconsistent load rows. The isolated plate calculation gives a maximum bearing moment of 76.5 N m against an 80 N m proposed bench test. The LC8 equivalent static load is 3,692.1 N against an assumed 4,150 N rating, a ratio of 1.12. Confirm the actual 61810 variant. The table comes from the isolated plate model. Repeating the frame calculation is still required.

With this table `calc_arm.py` counts 110 checks. Two pre-existing LC7 exceptions miss their nominal marks. The trunnion gives 1.47 against 1.50, and one clutch alone gives 1.21 against 1.30. In addition, the program excludes three hard landings. In two rear cases the trunnion carries 2,579 and 2,390 N against 2,240 N. In the front case a clutch carries 4,660 N against 3,420 N. These overloads remain real limitations of the model regardless of the script's exit status. The other exclusions are the LC5 120 N lateral bearing assumption and unmodelled roller wear and end loading.

On the Cloud, 43 regression tests passed across the plate, joint, pressure patch, ring solver, wheel clearance, freeze and mass transfer modules on `fb44d7e`. Reproduce from `mk3/cad` with `python -m unittest test_plate test_joint_contact test_pad_contact test_ring_solver test_room test_freeze test_to_sim`. The updated arm summary gives the same 110 individual rows as the first recalculation.

Use the environment in `mk3/handoff/tools/README.md`. Run each large job separately and use a fresh cache per geometry, frame model and solver revision. Baseline `b7a5db0`, old fixed-state probe `13c7645`, common-area replay `57e1816`, coupled joint `91ee876`, wheel rerun `6d16b8b`. For the two probes the influence solutions may be reused only when the frame, mesh, assembly and right-hand sides match.

```bash
python mk3/cad/calc_drop.py --only=front
python mk3/cad/calc_drop.py --only=rear
python mk3/cad/probe_deck.py
python mk3/cad/probe_deck.py --refine
python mk3/cad/probe_joint.py
python mk3/cad/probe_joint.py --refine
python mk3/cad/calc_room.py
```

A completed fixed-state replay with a failed strength criterion returns 1. A traceback, early exit or missing load case is inconclusive. The coupled probe checks the solver and prints diagnostics, with no release verdict. The two local element sizes, 1.20 and 0.75 mm, test sensitivity near the deck. They do not refine the entire side plate or search for a shifted worst angle.
