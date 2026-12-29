# Mk3 checks before filming

This is a pre-production engineering study. See [the current mechanical results](../evidence/mechanics/) and [delivered simulation film](film_edition.md).

Branch `codex/mk3-film`. Engineering candidate. **No hardware built or measured. No film frames rendered.** Keep the original [load-path study](redesign.md) for the calculation of the machined 7075-T651 deck. Its most severe refined rear-arm case was 156.01 MPa on f92753b. The revised rim and outer skate change inertia slightly.

## Two different jobs for the lower rim

The rear sector carries the peak tilted impact. The sector near the arm has to let two spring plungers pass between the nuts. A single uniform reinforcement across both groups satisfies neither requirement reliably. Dimensions below refer to one side before the C2 copy. Angular coordinates are those of body.py.

The development allowance agreed with the owner is the 2.94% result as reported for the tilted landing. The unrounded result was 2.94119%. This concerns that exceptional load only. The original 2.50% engineering screen remains visible along with failed exit codes. There is no new PA12 material data and no change to the repeated-use criteria, cold tests, arm clearances or force limits.

| Design | Local mesh nodes | Peak strain | Finding |
|---|---:|---:|---|
| f92753b round lands | 315,710 | 3.59822% | Concentration at the lower nut near 200° |
| Straight-ended backing | 283,797 | 2.94119% | Overlap with panel lugs, discard |
| 9b64d52 tapered backing, 1.3 mm | 283,524 | 2.91252% | Static panel screen passed. Four detent conflicts during motion |
| c8a8028 deep backing, 3.3 mm, rim alone | 295,717 | 2.52269% | Peak moved to r 248 at 198°. Recheck there |

All four rows use **the same 480 f92753b force vectors**. The first three changes are comparisons of rim geometry. The critical vector totals 41.6738 N at 285°, |y| 155 mm, nominal shell, 35.7 kg, 0.22 m. The web is 1.5 mm thick throughout the bending span. Local mesh targets are 0.75 mm at (r, angle) = (286, 191), (286, −11), (241, 159), (241, 200). The two retained-basis maxima were independently recovered by solving directly at the selected load, giving 2.91251989% and 2.52268730%. That checks linear superposition at the controlling vector. Mesh sensitivity, bolt compliance and excluded elements next to the clamps and carbon remain separate questions.

At b9630ee the six front lands retain the round transition and M3 × 6 screws of f92753b. The last three at 200°, 208.5° and 216.5° share a continuous 3.3 mm backing. The radial section runs from r 238 to 250, with Bézier controls at 242 and 245 mm on the two tangents. The angular transition starts at 197.5° and rises in 5 mm of tangential travel. The new floor under each rear nut is 3.0 mm. M3 × 8 preserves nominal engagement of 1.5 mm in a 1.8 mm nut. Each nut still has a full 8 mm diameter supporting land before cutting its pocket. Preserve the 0.3 N m torque assumption pending creep and pull-through tests.

### Rebuilding and resolving the contacts

The 9b64d52 assembly weighs 35.6127 kg and the 3.3 mm version with its alternative skate weighs 35.6243 kg. The deep front reinforcement and its longer screws produce 32 unproven motion clearances. Remove this version from consideration. On b9630ee the 1,232-part assembly with 458 screwed joints weighs 35.6026 kg. The complete kinematic sweep passed, including all 409 tested arm to body pairs. This only establishes unloaded clearance.

The mass and height envelope remains 35.7 kg from 0.22 m and 39.7 kg from 0.20 m. Recomputing the contact for each drawing moves the global force maximum from 53.20 N on f92753b to 96.84 N for 9b64d52 and 159.68 N for c8a8028. At the same pitch of 300°, nominal shell, |y| 155 mm, 35.7 kg, the first value was 46.91 N. The additional reaction acts mainly in the inner 252–262 mm band. At 9b64d52 the nominal strain instead peaks at 255° and 44.06 N total. Do not equate the global reaction maximum with the maximum of the bending strain.

The six isolated CAD tasks for b9630ee passed. Full checks found zero problems in 1,232 solids and 458 joints. The separate sequence test admitted assembly and disassembly, including the front detents. The CAD to dynamics comparison is within its tolerance, with 0.475 kg instead of 0.484 kg on the front tip. The c8a8028 sequence trial left six pieces stuck. Its full geometry check was stopped early.

### Refined PA12 under each assembly's own contact loads

Replace the entire vector of 87 reactions for every case when the rim changes. The standard contact solve fixes the inside of the rim through r = 238 mm. The refined structural replay holds it at the nuts and permits unilateral contact with the metal. This distinction matters because increasing the stiffness can increase the imposed load. Each row has an independent direct solve of its critical case after the retained-response sweep.

| Design | Local mesh nodes | Peak strain | Load at peak | Location and state |
|---|---:|---:|---:|---|
| 9b64d52 | 283,524 | 3.90924% | 77.5729 N | r 236, 201°, 285° pitch, nominal, 35.7 kg, lateral offset 155 mm |
| c8a8028 | 308,113 | 3.38373% | 100.2445 N | r 248, 198°, 285° pitch, softest shell, 39.7 kg, lateral offset 142 mm |
| b9630ee | 362,016 | 3.38095% | 100.3360 N | r 248, 198°, 285° pitch, softest shell, 39.7 kg, lateral offset 142 mm |

The 3.3 mm version adds the local focus at r 248, 198°. The rear-only b9630ee also refines r 239, −19.5°. Its greatest normal reaction across all cases is 159.788 N. The worst strain was recovered independently as 3.38095236%. The front change clears the detents but leaves the rear concentration. All three rows exceed the 2.94% development allowance. Changing both the contact set and the mesh in one comparison does not isolate a mesh effect. The tapered 1.3 mm version uses the same four targets as the reference replay above.

### Simultaneous wheel and flange contact

At b9630ee with the optional tangent relief, check whether a wheel reaction still acts on a closed gap after changing the support model. At 285°, |y| 155 mm, nominal shell, 35.7 kg, the original contact solution totals 121.36849 N. Tightening the pivot tolerance alone reproduces that value. Applying those same reactions to the rim held by its nuts leaves up to 4.03218 mm of opening at a station still carrying a force. This breaks complementarity. A force can push only when the corresponding gap closes.

Let G be the original relative compliance, S the clamped PA12 contribution included in G and W the nut-supported response to both wheel and metal loads. Assemble the block matrix A by adding G − S to the wheel block of W. Solve for wheel and seat pressures together. For each eligible contact i require force zᵢ ≥ 0, gap gᵢ = bᵢ + (Az)ᵢ ≥ 0 and zᵢgᵢ = 0. If the wheel has moved off a radial band its force is zero. Repeat this solve at every trial force in the drop-energy calculation. Recheck the signs and open gaps at the end of the active-set iteration. A cycle or nonfinite solution aborts the calculation.

With the original common 280 mm arm, the 285° case now gives 93.89264 N. Over 480 cases the maximum is 131.57229 N at 300°, |y| 155 mm with the same nominal shell and mass. No seat bin potentially affected by the plate relief carries force in this sweep. The six-focus strain replay reaches **2.39553%** at r 248, 198°, pitch 285°, |y| 130 mm, softest shell, 39.7 kg. The critical force is 55.4356 N. The direct solve gives 2.39553001%. This passes both numerical screens under this assumption. The contact solve and strain recovery still use different meshes.

The opt-in `probe_support.py --relief --output loads.json` implements this contact law through `calc_room.stop`. Its default arm remains 280 mm. The archived batch used the isolated diagnostic driver on b9630ee with relief. For a comparison on this branch the installed rear backing is the newer C1 variant. The original freeze path still uses its own contact law. Re-run the full frame and clearance checks before replacing it. The model still maps a station load to the frame instead of resolving the joint stiffness at every nut.

A separate sensitivity run balances the plate and wheel moments at each station radius. It uses the transpose of the wheel-edge fit to distribute force, with the original 6° spread. Maximum imbalance was 3.9 × 10⁻¹⁴ N and 7.0 × 10⁻¹² N mm per unit reaction. At 300° the total falls to 75.69582 N. Static balance is necessary. It cannot establish the true compliance of a rubber edge under a concentrated impact.

With paired wheel moments and the V4 relieved plate, the six-focus strain check gives 2.22214% at r 248, 198°, pitch 285°, |y| 142 mm, softest shell, 39.7 kg. The critical resultant is 31.5866 N and the independent solution gives 2.22213821%. With guided feed, relieved plate and the original contact law the V4 gives 2.30775% at r 247, 198°, |y| 155 mm, nominal shell, 35.7 kg. That variant still has twelve clearance flags. These operators and support conditions differ. Choosing the smallest strain across them would not validate a design.

### Continuous rear transition

At 687d7b6 the angular and radial thickness factors multiply on one rational B-spline face. Both factors meet their constant portions with zero slope. This removes the change in gradient where two independently cut ramps met. The angular transition spans 197.57° to 198.90°. A Bernstein bound in `test_smooth_backing.py` checks that the new solid lies within the old support envelope. All three 4 mm radius seating circles remain intact. Analytical integration predicts 36.370369 mm³ less material per side. Adaptive CAD integration gives 36.370371 mm³. Nominal assembly mass is still 35.6026 kg. The unloaded sweep passed with 410 arm-to-body pairs. The real bearing, PA12 creep, manufacturing tolerance and fatigue remain unmeasured.

Recomputing the 480 wheel reactions on this geometry with the original contact law gives **2.74982%** under local refinement at six foci. The controlling vector totals 99.8042 N at 285°, |y| 142 mm, softest shell, 39.7 kg, 0.20 m. The direct solve gives 2.74982014% at r 248, 198°. This meets the agreed exceptional screen and exceeds the initial 2.50%. The coarser maximum was 1.91579% at a different location. Neither the agreement at fixed mesh nor these two levels prove convergence.

OpenCASCADE could not certify the tessellation of the long rational face at 0.05 or 0.10 mm. The clearance-only copy in 72bb8ea splits that face at exact parameter values and restores the pocket trims on the flat land. The original face remains in the CAD and finite element models. The drilled left and right volume differences are each below 0.00003 mm³. Both copies pass the 0.05 mm test without increasing the tolerance. The temporary face partitions are unsuitable for meshing solids.

The independent V5 geometry run reports 1,232 parts, 458 joints and zero interference, joint, connectivity, envelope or mesh problems. The corresponding nominal Colab assembly check with the clearance copy gives 319 moves in its top-level sequence. The proof retains 17 groups that move as one and 25 permanent joints made in place. The two jobs have different source hashes. These are individual checks, separate from a release freeze.

A further prototype combines the continuous ramp, the 27°–35° plate relief, the guided feed and the paired contact moments. Its 667,244-node frame uses a single 358,462-node rim for both contact and strain. The elastic transfer has maximum unit-force and unit-moment residuals 1.27 × 10⁻¹³ and 9.59 × 10⁻¹² mm. Across 480 drops the largest resultant is 79.32979 N at 300°, nominal, 35.7 kg, |y| 155 mm. No seat bin flagged for possible removal carries a reaction. Maximum strain is **1.39086%** at r 236, −20°, pitch 60°, |y| 142 mm, softest shell, 39.7 kg, 22.6756 N. The direct answer is 1.39085854%. The maximum has moved outside the previous six refinement foci. Recheck that region, joint compliance, the shifting footprint and the clearance envelope before drawing conclusions. Several variables changed together. This does not isolate a material benefit.

## Folded front skate and loaded wheel clearance

A 1 mm inward shift of the entire skate reduces the housing gap from 1.4414 to 0.4462 mm. Instead the outboard PU shoulder alone is relieved. The 80 mm crown, r 26.5 cylindrical bond and inboard profile are unchanged. The two cubic sections leave a 0.6 mm bead land. Nominal volume drops from 54,682.82 to 46,039.76 mm³. Scaling the original assumed 57 g by the volume ratio gives 47.99 g. Actual tread width, bond area, runout, tyre life and remaining stock need measurement. Only the outer front wheel is modified.

On the reference frame, evaluating this new footprint in all 480 coupled landings gives **1.62833 mm minimum free slack** at station 71, pitch 225°, |y| 130 mm, softer shell, 39.7 kg from 0.20 m. This screen uses the original skate mass and no reaction on a separated surface. The original footprint gave 73 N against a 10 N limit.

The reference plate at the 45° landing has a sampled raw separation of 0.38025 mm. The centre of the angular bin lies beyond the active stations. The closest actual plate node to the loaded shell corner at −47.1703° is 0.39061 mm away. This is below the 0.5 mm minimum even before the sampling correction. These are unsigned distances. Zero corrected distance cannot be interpreted as measured penetration.

The two original LED leads give corrected distances of 0 / 0 mm when stationary, 0 / 0.30809 mm when stretched between supports, and 0 / 0 mm when following the web. The required distance is 1 mm. All three hypotheses keep the rubber in the search. Extra chord length across the three spans is 0.04349 / 0.12411 mm. Assuming the wire follows the web is insufficient. Verify controlled slack, capture, minimum bend radius, slip, current and service access before routing on the protected inner face.

The b9630ee contact sweep gives no secondary reaction on the new tread. Four clearance screens remain below their limits. Both plates give a conservative zero at 45°, lateral offset 142 mm. The right LED lead is critical at 255°, the left at 30°, both at 155 mm.

An independent check of the left plate at 45°, 155 mm, 35.7 kg, nominal shell, uses quadratic element bounds and a 0.025° angular grid. On the stock b9630ee plate the corner witness is 0.39012 mm before deductions. With the optional tangent relief (1.5 mm maximum removal) the corrected lower bound is 1.43949 mm, and the corrected corner witness is 1.76028 mm. Reproduce with `python mk3/cad/probe_trim.py stock` and `python mk3/cad/probe_trim.py relief` in separate caches. This is a local result. Check the 142 mm offset and both sides, the bolts, the thermal path and the strength of the relieved plate.

On the V4 guided-feed variant with the same 27°–35° relief, the 45° drop at |y| 142 gives a 1.36084 mm corrected lower bound. At 60° and |y| 155 mm the original angular start is too late. A node at the loaded edge has a 0.41083 mm witness to the wheel corner and only 0.09370 mm after correction. The absence of a strictly interior witness does not imply 0.50 mm of clearance. The next comparison translates both tangent arcs to 18°–26° to bring the −30° location onto the constant-radius part. The 1.50 mm depth and the 8° transition width are unchanged. Static CAD removes 1079.69 mm³ per plate, adds no volume and leaves at least 3.00 mm between the removed volume and all nine 6 mm radius bolt lands.

A prototype routes a flexible feed to the inside through two 1.20 mm bores per plate. Unloaded separations were at least 1.641 mm to the arms and 7.932 mm to the wheels. The smaller plug fits inside the envelope tested. With 6.5 mm axial withdrawal, the wheel clearance exceeds 18 mm. At full stroke the preliminary bend radius is 10.12 mm against a 10 mm target and the tension margin is only 0.030 N. Verify fatigue and dynamic loads, the current limiter, the external connection, the contact resistance and retention. The body drawing on the branch still uses the original leads.

On the V4 guided-feed variant, motion following the web gives a minimum corrected clearance of 1.50249 mm across five sampled guide and wire positions with the tyre included. Extra path length peaks at 0.73685 mm against 0.90 mm available. This is a geometric interpolation of web displacement, without cable stiffness, strain or slip dynamics. The fixed-guide failures in the original screen remain in the archive.

For the V5 18°–26° relief, moving the transition clears the two 60° cases but leaves a witness at 75°, |y| 155. Below are corrected lower screens for the left side in mm, nominal shell, 35.7 kg. At 75° the raw upper witness is also just 0.34436 mm. A zero lower bound alone would be inconclusive. The witness rules out the required 0.50 mm even before the 0.40 mm sampling allowance.

| Pitch | Offset 142 mm | Offset 155 mm |
|---|---:|---:|
| 30° | — | 2.50103 |
| 45° | 1.67513 | 1.78005 |
| 60° | 0.53293 | 0.64526 |
| 75° | — | 0 |

## Arch and right plate under front-arm impact

Separate the two aluminium parts at y = −65 before meshing. The 6060-T66 tube uses 160 MPa nominal yield pending verification after forming. The 6061 plate uses 276 MPa. Both use E = 70 GPa. The four unsupported cases are LC7 and LC7b at −10° and 60°, motor at zero, wheel y −46 mm, side −1. A seat mask in the plate does not justify omitting adjoining tube material. The newer probe reports the additional region separately. Here the 60° cases control.

| Model, 1.2 mm local target | LC7 tube / plate, MPa | LC7b tube / plate, MPa |
|---|---:|---:|
| Allowable | 106.67 / 184.00 | 133.33 / 230.00 |
| Tied, original seat mask | 290.90 / 219.15 | 337.45 / 254.62 |
| Elastic layer | 193.97 / 212.13 | 225.06 / 245.58 |
| Elastic layer with R11.5 relief on end walls | 234.25 / 213.36 | 271.45 / 246.99 |

The illustrative layer has E = 1,000 MPa, ν = 0.35 and assumed thickness 0.2 mm. The corresponding stiffnesses are 5,000 and 1,852 N/mm³. Matching quadratic triangular faces use a consistent interface matrix. Sampled and Bernstein upper bounds are in the logs. The relief reduces peak interface compression but increases peak metal stress. Reject it. These runs fill the arch bores, omit screw preload and allow tensile traction indefinitely. They cannot establish adhesive strength, fatigue or the response after debonding.

### One-piece alternative

Machine the arch and plate from one stress-relieved 7075-T651 blank per side. The channel floor and two walls are 1 mm thick. Three 3.2 mm bridges at the spokes and two lands at the panel screws interrupt the open channel. The two candidate end tapers are 14 mm and 12 mm. A 5 mm end mill with 0.4 mm corner radius opens the channel axially. The root has a 0.6 mm fillet. The plate in this study has explicit clearance holes and no arch joint. Use the same certified 430 MPa minimum yield assumption as for the deck.

The first 14 mm runout check used a 1.2 mm local target, 756,868 nodes and 155,036 right-side elements. LC7 and LC7b at 60° gave arch maxima of 272.09 and 315.26 MPa. Plate maxima were 240.88 and 278.90 MPa. Minimum calculated factors were 1.580 and 1.364 against 1.5 and 1.2. Run `probe_monoblock.py --runout 14 --size 1.2` for the one-sided comparison. Use `--size 0.75 --extra-focus` with runouts 12 and 14 for the local refinements. The equations retain the original attached inertia and the simplified opposite plate. The archived runs used the f92753b baseline. Newer checkouts use their own attached masses. The test judges the arch even inside the former seat mask. The root and the spoke need local refinement. The open channel loses torsional rigidity. Check cross-section warping, service access, pack fasteners, distortion and impact response before selecting the part.

The one-sided 14 mm runout reaches **303.273 MPa** on LC7 at −10° at the 0.75 mm local target (1,003,453 nodes). Its factor drops to 1.418 against the required 1.5. Reducing the runout to 12 mm avoids several short edges but gives **343.581 MPa** on LC7 and **399.191 MPa** on LC7b at 60° (1,004,464 nodes). The corresponding factors are 1.252 and 1.077. Both comparisons use an additional local target near (148, −79, 176) mm. Do not select either design from the coarse results alone.

The separate two-sided prototype removes both tube joints, changes the upper rim screws and uses tapped battery seats. It weighs 35.650 kg. The ten unloaded rim sectors have zero common volume with their plates, and all 36 upper tool paths clear. Lowering the proposed battery torque to 1.1 N m gives 28.8 MPa nominal washer pressure. Pullout, preload loss and slip under impact remain open. The sustained 25 W processor test at 40°C still air gives 105.6°C at the junction against 99°C. At 15 W it gives 80.4°C, with 67.7°C housing air. Also check the carrier board rating. Neither thermal calculation is a hardware measurement. Complete service access and all load cases remain mandatory.

With both replacement plates present and a 1.2 mm local target, the arch gives 260.948 MPa in LC7 and 301.319 MPa in LC7b. At 0.75 mm the maxima rise to **332.457 and 385.519 MPa** against 286.667 and 358.333 MPa. Increasing the root radius from 0.60 to 0.95 mm reduces those values to 317.502 and 368.885 MPa. The plate itself reaches 258.242 and 298.974 MPa. The stress concentrations near the root still fail. A small affected volume is not a waiver. The finer solution is not a converged fatigue result.

## Simulation and film checks

The simulation using the 35.6027 kg mass table is a diagnostic on 9ff2d14. It predates the new hardware candidates. The archived c6/c7 snapshots and the planned shots are preserved. Unfold, push and ramp have new diagnostic recordings with maximum filtered wheel loads of 678.73, 806.69 and 610.81 N. The separate high kerb test ended at x 2.27 m instead of beyond 4 m. The planned shot uses a lowered kerb.

With the mast stowed at a cold start, the perception stack has no verified exit direction. Three releases at 99°, 100° and 101° reached 2,795, 2,953 and 2,925 N on the left wheel. None returned to drive. In a separate test with an earlier survey, braking the body against an airborne wheel lowered the 100° peak from 2,282 to 1,551 N. Two excursions exceeded the repeated 1,440 N limit, position error reached 3.64 m and drive did not resume by 8 s. Keep the experimental controller out of the release. The previous stair proof also recorded a fall.

The planned silent sequence is 2,659 frames at 24 fps. Omitting recovery and stairs would give 94 s. Omitting the optional lane as well would give 88 s. These are duration estimates only. No replacement edit was approved. The historical archives resolve 2,515 frames with lane absent. The old motion takes lack full substep force evidence. The archived café and desk door poses also differed in length from their velocity tracks. New cuts preserve synchronized tracks and the full source load history. A cut cannot clear an overload earlier in its source.

See [observability and release timing](research.md) for the mapping and tracking diagnostics, correction to the historical stair positions and a static support bound. These studies do not qualify a new controller.

### Continuous round and paired controller tests

Seed 0 reached all 20 goals without assistance in 1,387.0 s over 568.1 m (survey distance 363.6 m). The simulator counted no falls, no person contacts and one contact with the loose ball at 386.64 s. The barrier entered at 730.5 s and left at 754.7 s. On-screen actors still overlap each other or the surroundings, including 296 mm for a pedestrian and chair and 225 mm for the car and ball. The robot's contact score is not a scene-clearance check. Finishing the dock goal 0.27 m from its nominal point does not demonstrate physical engagement of charging contacts.

The run started on 9ff2d14. After a cloud restart the 800 s saved state supplied 48,000 recorded frames and 402,457 integration samples, the MuJoCo state, controller, actors, random streams, identifiers and recorder. The decisions at 805.1 and 805.2 s match the interrupted log. There is one timeline. No poses from the interrupted tail were appended. The final file contains 83,220 frames at 60 Hz with 695,957 force samples including refined steps. This round does not include subsequent plate, guide or navigation changes.

`Play` reports a pass under its mission criteria. `filmspec.load_limits` rejects the same data. The peak 15 Hz lateral front-arm force is 85.69849 N against 80 N. All 66 repeated-impact crossings are on the front arm. At most one is allowed. The left and right filtered wheel peaks are 952.70 and 873.70 N. The report marks the 66 event times on the recorded trajectory, using 5 Hz display positions. Event ratios refer to the first detected crossing of each excursion.

| Local replay, same initial state | Side force at 150–190 s, N | Repeated crossings | Side force at 450–485 s, N | Repeated crossings |
|---|---:|---:|---:|---:|
| Unchanged | 59.72 | 1 | 85.70 | 3 |
| Reverse yaw capped at 0.6 rad/s | 53.37 | 0 | 76.45 | 2 |
| Anticipate turning cost | 55.52 | 1 | 61.97 | 0 |
| Both | 55.46 | 0 | 47.00 | 0 |

The readings concern these windows only. In the separate pedestrian turnaround scenario the unmodified clearance was already 0.49 m against 0.80 m. The cap gave 0.32 m and the turn-cost variant made contact. Do not select a controller on the short-window force reduction alone.

For the seven historical round clips, a common 60 Hz grid was used to minimize mean squared horizontal position differences with time translation only. All seven windows have enough duration. RMS errors range from 0.05273 m (lowered kerb) to 1.04964 m (sensor view). The independently selected sensor and wide windows move to 1170.45 and 1066.28 s and reverse relative order. Spatial proximity cannot establish the same narrative, visibility, actor states or camera coverage. All seven clips inherit the parent load rejection.

## Reproduction

Run these in the project environments. A coupled frame solve needs a high-memory host. Use a fresh cache per design. A nonzero result may be a measured failure. Inspect the final line and complete logs before interpreting it.

```sh
python mk3/cad/freeze.py --rev b9630ee --work /tmp/gyra-rear --only build sweep bom to_sim sequence 'checks --full'
python mk3/cad/probe_landing.py --output loads.json --clearance
python mk3/cad/probe_rim.py --retain --sweep loads.json --focus 286 191 --focus 286 -11 --focus 241 159 --focus 241 200 --focus 248 198 --focus 239 -19.5
python mk3/demo/film/preflight.py
```

For the original geometry probes, use b95836b with unchanged frame and arm parts. Run `python mk3/cad/probe_landing_gaps.py` and `python mk3/cad/probe_arch.py --size 1.2 --bond 5000 1852`. For mesh comparisons replace loads.json by the archived torus-loads.json. Use the first four focus options for the comparison table.

Only a complete successful freeze, a fresh matched controller and trajectory, the verified town and workshop assets, assembly proof, all-frame geometry and force checks can support the final shots.

### Comparing plate outlines

Use `python mk3/cad/probe_trim.py uniform --matrix` for the 244.5 mm plate blank. Replace `uniform` by `stock`, `relief` or `broad` for the original edge, the 27°–35° transition or the 18°–26° transition. Use a separate mesh cache for each design. The single-case default retains the 45°, 155 mm nominal comparison. A matrix contains 13 angles from 0° through 180°, two offsets (142 and 155 mm) and two paired conditions (35.7 kg nominal from 0.22 m and 39.7 kg soft from 0.20 m). Each case tests the loaded left plate against the PA11 and core sections. Exit 2 indicates a counterexample. Exit 3 indicates unresolved bounds. A passing subset cannot qualify all angles, offsets, shell/mass combinations, tyres or the right plate.

Changing only the blank radius removes the angular transition entirely. The slots of the printed part stay fixed. A standalone CAD check gives 3143.79 mm³ removed, zero volume added, a minimum 3.00 mm between the cut and each 6 mm radius screw land, and no slivers. The nominal radial difference to the arch is now only 0.50 mm. The drilled part, adhesive edge, ledges and tolerances, arm interfaces, temperature and loaded plate strength require independent checks. The archived STEP is an undrilled comparison blank.

The uniform blank passes all 52 targeted left-side cases. The smallest corrected radial lower screen is **1.41226 mm** at 180°, |y| 142 mm, softest shell and 39.7 kg. For the nominal 75°, |y| 155 mm counterexample to the broad relief the corrected lower bound becomes 1.78233 mm. The independent stock V5 clearance run reproduced every one of the original 480 station-force vectors exactly. With the temporary triangulation copy it reached the end of the screen and identified four failures. Both plates fail at 45°, |y| 142 mm and both original leads fail (left at 30°, |y| 142 mm and right at 255°, |y| 155 mm). These are minima after deductions. A displayed zero does not establish physical overlap.


On the uniform plate with the stock electrical feed the 480-case recomputation gives 2.74816% strain on the six-focus mesh, confirmed at 2.74815588% by direct solve. Peak location is r 248, 198° at pitch 285°, |y| 142 mm, softest shell and 39.7 kg. The critical force is 99.7326 N. This is a clearance change with little effect on that strain. The assembly check reports 1.54 mm on each plate. It tests force and moment extremes retained at each pitch, against wheel parts other than rubber for the plate. It does not evaluate 480 exact minima. Both original leads still fail their separate 1 mm requirement.

### Electrical feed on the uniform plate

The prototype uses two 1.20 mm insulated feed bores per plate, a sliding ribbon and a rear saddle over the change in web height. The branch still builds the original electrical feed. The comparison archive includes the experimental CAD sources, the geometric checks and the matched load data under `swarm/jointfeed` and `load-fast`. The undrilled blank and the single-sector STEP are separate studies of the earlier geometry.

The wheel, arm and body build contains 1,251 parts. The nominal solid intersection check covered 23 feed parts against all neighbours with overlapping bounding boxes. None of the 150 candidate pairs had a common solid volume greater than 0.00001 mm³. Nominal contact alone says nothing about clamp pressure. The first mesh attempts failed the 0.10 mm tessellation check on the rear saddle at 0.266 mm. For sampling only, clipping a copy of that solid into 48 pieces preserves its volume to within 0.000001 mm³ and passes both 0.10 and 0.05 mm checks. Internal cut faces remain in the sample.

The landing calculation uses 664,107 frame nodes and 87 stations. At each load it checks the two ribbons, two guides and right saddle against 130,185 wheel samples including rubber. The 3° angular bins are −24° and −162°. The model moves those five parts with the interpolated web displacement w. It reports sqrt(max(0, d² − 0.4²)) in mm for nearest sample distance d. It estimates required positive travel from the excess polygonal length of (r, w(r)) over a straight radial segment from 220.4 to 284.7 mm at 0.1 mm spacing. The rear ramp is not straight in the real design. This diagnostic omits guide stiffness, return travel, friction, wear and the conductor's strain field. An unsigned distance between sampled surfaces cannot certify absence of penetration.

All 480 distinct combinations of pitch, offset, mass/drop and shell were evaluated directly for this five-part check. The minimum corrected distance occurs on the right guide at 285°, |y| 155 mm, softest shell and 39.7 kg. It is 1.49955 mm against a 1.00 mm target. The two ribbon minima are 1.70797 mm left and 1.70542 mm right. The largest estimated travel is 0.76622 mm against a 0.90 mm stop, on the left at 60°, |y| 142 mm, softest shell and 39.7 kg. The remaining 0.13378 mm would have to cover travel error and tolerances. No allowance has been established for these.

The archive audit checks all case keys, recomputes distance corrections and matches the 87 stations one-to-one by angular cell and positive radial overlap. Radial endpoints differ by up to 1.01641 mm between the two frame meshes. The largest individual station load difference is 18.55467 N. The mechanical change and the remeshing are confounded. Do not assign this whole difference to the holes. Use a fresh strain solve with the corresponding station loads.

This prototype also removes the former wire cleats and lip recesses on the PA12 sectors and the outer routing channels on the side plates. On the six-focus mesh with 358,462 rim nodes, transfer of the corresponding 480 loads gives 2.06138% at r 234 mm, 199°, pitch 285°, |y| 155 mm, nominal shell and 35.7 kg. The critical vector totals 121.3594 N. A direct solve gives 2.06138197%. This is a different printed geometry from the 2.74816% result. The peak moves near the fastener support.

The CAD archive includes a partial assembly with the drilled plates and revised sectors at `swarm/jointfeed/local/study.step`. The round trip preserves all 41 solids, with a relative volume difference below 1e-8. No fasteners, wheel, arms or electronics bays are supplied in that STEP. Assembly order, isolation, service access and whole-robot checks on this combination are outstanding.

A seventh 0.75 mm focus at r 234 mm and 199° gives 358,579 nodes. With the identical 480 load vectors, the same landing controls, with a direct strain of **2.05357415%** at r 247 mm, 199°. The two maxima differ by 0.00781 percentage points but their radii differ by 13 mm. Retain the larger 2.06138% for comparison and inspect both regions in any physical test. Both runs pass the original 2.50% strain screen without invoking the 2.94% allowance. This local perturbation does not establish mesh convergence, dynamic contact validity or fatigue life. The two runs use the same material law, the same screw support idealization and the same exclusion of elements touching fixed nodes or the carbon interface.
