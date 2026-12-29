# Mk3 load paths • channel and continuous lip

These numerical comparisons document an intermediate redesign. See [the later evidence](../evidence/mechanics/#deck-rim-and-folding-interfaces) for the current channel and rim.

Branch `codex/mk3-load-paths`, 23 December 2026. **Numerical study. Release blocked.** These figures supersede the corresponding baseline values only for the revisions identified below. [Earlier load path and contact model](load_path.md).

## At the time of this study

Keep the machined channel for further tests. Reject the current printed rim for manufacture. The right plate and arch model, folded skate and loaded wheel clearances also miss their criteria. No change has been made to a strain or clearance threshold to accommodate these results.

## Deck

The rail no longer stops at a semicircular cut through a loaded bend. The 300 × 120 mm channel ends with its rails at |x| 150. It has a 4 mm web, 7 mm rails, inside R4 and outside R7. The upper IMU mounting face, x positions of the screws, mounting height and four windows are unchanged. The extra millimetre lies underneath. This deletes the short ears near the drawer and 14 press nuts. Check payload containment, machining distortion, harness clearance and the actual shoulder screw before ordering.

Require stress-relieved 7075-T651 with certified yield ≥430 MPa and tensile ≥490 MPa in the relevant directions. The choice also gives thread margin. A 240 MPa alloy with the same elastic modulus would have little margin in the rear arm case and would not satisfy the present thread screen at the same preload. All frame pieces still use 70 GPa, ν = 0.33. The deck density is 2810 kg/m³. The fatigue screen uses the existing 97 MPa long-life endpoint as an assumption, not a measured S–N curve for machined and anodised 7075. A certificate cannot establish fatigue strength.

### Same front states, MPa

`probe_deck.py` on 4123202, 652,774 and 811,452 nodes. The earlier reference used the same common-area contact model. The new tangent is within the refinement ball around the old relief. LC7 and LC7b use the more severe of two fixed states for each part.

| Case | Earlier deck | Earlier refined | Channel | Channel refined | Channel allowable |
|---|---:|---:|---:|---:|---:|
| LC5 | 233.655 | 249.988 | 102.324 | 103.014 | 286.67 |
| LC7 | 296.4 | 316.2 | 129.3 | 130.2 | 286.67 |
| LC7b | 343.4 | 366.3 | 149.6 | 150.6 | 358.33 |

The deck stress change between meshes stays below 1% in these cases. Both runs return 1. **The right plate assembly still fails.** LC7 and LC7b peaks of 250.0 and 290.2 MPa in an extremely flat tetrahedron (quality 0.003) near (235, −62, −69) move to 213.6 and 247.2 MPa at (226, −68, 41). The second concentration is present on both meshes, near the end of the arch. The model merges the arch with the plate and uses the plate's 276 MPa yield throughout. Even that assumption misses the limits of 184 and 230 MPa. Separate the 6060-T66 tube, adhesive and plate, check the material allowables after rolling, and resolve this termination before release. Refining the deck alone cannot qualify it.

### Full arm sweeps on a5528d1

| Case | States front / rear | Front MPa | Rear MPa | Required yield factor |
|---|---:|---:|---:|---:|
| LC5 | 200 / 200 | 102.32 | 105.07 | 1.5 |
| LC7 | 300 / 300 | 129.26 | 131.18 | 1.5 |
| LC7b | 300 / 300 | 149.58 | 151.46 | 1.2 |
| Slab A | 300 / 300 | 104.40 | 106.85 | 1.5 |
| Slab B | 300 / 300 | 104.72 | 106.06 | 1.5 |
| Slab C | 300 / 300 | 116.09 | 118.93 | 1.5 |
| LC8 | 2448 / 5508 | 22.49 | 34.72 | 1.2 |

The individual arm sweeps only judge the deck and screw screens. LC8 includes the trunnion, the first six cases give it no credit. The largest stress is at (−148.82, 50.07, −85.64) mm. At 151.46 MPa the yield factor is 2.84. Each pressure pattern is solved before forming the load matrix W. For W = A B, the von Mises seminorm at a Gauss point under column j is bounded by the 2-norm of the responses to A times the 2-norm of column j of B. Maximising each response over the Gauss points preserves the bound. The implementation splits singular values equally between A and B, retains all of them and evaluates candidates directly. Screw discs and their immediate neighbourhood remain excluded.

The two sweeps cover 4,148 and 7,208 states respectively. Diagnostic LC8 states without support are excluded from the count. The stresses are maxima on a finite set of arm and contact states.

### Refined rear sweep on f92753b

The 7,208 rear states were repeated with a 0.75 mm local target at the previous maximum, using 790,942 frame nodes. Peaks in table order were 108.48, 135.13, **156.01**, 110.10, 109.24, 122.56 and 36.07 MPa. LC7b increases 3.0% relative to the earlier sweep, giving a factor of 2.76 against yield at (−149.21, 49.68, −85.62) mm. The peak combined stress in the class 10.9 shanks is 621.6 MPa against 900 MPa in LC7. The deck and screw screens returned zero failures. This comparison includes small changes to attached parts and their inertia between revisions. The arm sweep uses the existing contact assumptions, including the treatment of the seats and threads.

### Fasteners

Screw reaction checks are separate from stress checks. The aluminium threads are through-tapped M4 × 0.7 with 7 mm nominal engagement, of which 5.6 mm is counted. The half-circumference shear estimate is π × 3.3 × 5.6 × 430 / (2√3) = 7207 N. Test stripping, countersunk head strength and combined loading on the actual joint. The kernel now stops at the near wall of the channel. The old 9.4 mm blind-depth label was incorrect even though the cutting solid already traversed all 7 mm.

The force histories above used 8.8 fasteners at 3625 N assumed preload. The rear LC7 envelope has up to 81.5 N pull and 1570.5 N transverse load including 0.5 N for log rounding. Pairing independent maxima gives an upper bound. With nominal preload P and external load factor k, compare √((P+kT)²+3(kV)²) / 8.78 to shank yield. With k = 1.5 the bound is 631 MPa versus 640 MPa. With 20% more preload it becomes 690 MPa. These are bounds, not simultaneous measured loads. Commit e7701ac specifies 10.9 shanks at the **same 2.9 N m** with a 900 MPa shank screen. Neither the CAD solid nor linear frame stiffness changes. The stress check now pairs components on the same screw in each state. The earlier loads still provide the conservative envelope above. Do not apply a generic 10.9 torque. Qualify the reduced loadability of the flat head separately. At friction 0.15 at least one joint exceeds the assumed friction capacity in some cases. The no-friction strength screen does not prove that slip, fretting or preload loss are acceptable.

## Printed rim

The 18 through-arch nut centres move from 236.5 to 233.5 mm. All hexagons previously broke into the web. The new minimum radial ligament is 1.23 mm. The tube stays on its original circle. A cubic Bézier section leaves the land vertically at (238, 64.5) mm and becomes tangent to the 1.5 mm web at (249, 61.5). The controls are (238, 62.34) and (242.95, 61.5). Check the nut floor, thin arch walls and sustained preload experimentally. The FE model fixes areas near the nuts, excludes elements touching a fixed node or the carbon, and leaves screw bores filled.

| Geometry and model | Maximum absolute principal strain | Interpretation |
|---|---:|---|
| Baseline 6d16b8b, 480 landings | 4.594% | Fails the 2.50% limit, 42.30 N at pitch 255° |
| Fasteners moved only, 818cddd | 3.625% | Four rounded forces totalling 43 N |
| Tangent blend b3f0f86 | 1.962%, locally refined 2.042% | Same rounded loads only |
| Blend, recomputed wheel and frame contact | 2.119% | 480 loads, 141,394 nodes, 47.94 N at pitch 255° |
| Same loads, refined at both arch ends | 2.213% | 223,836 nodes. Maximum moves to r 283 at 191°, pitch 300° |
| Same loads, refined at the carbon ends and 159° | **2.962%** | 247,427 nodes. **Reject the recessed strip** |

The highest total force on the blended version is 58.86 N at 225°, which is not the critical strain case. The hand pull reaches 2.03%. The limit on the tested tumbled fall is separate from the tilted drop. The sweep samples pitch every 15°, five lateral positions, two shell assumptions and two mass/height combinations. A clamped rim gives the pressure patterns. A second solution allows unilateral flange contact and fixes the nut seats. Mesh replays conserve each station force and do not resolve the wheel again. They are sensitivity checks, not a convergence proof.

### Continuous track

From f64a2d4 the carbon bridge is alongside the LED, r 285 to 286.5 mm, under the lip. The radial LED wall now continues to r 283 at the strip ends. The 1.5 × 2.9 mm preformed arc leaves 0.5 mm of PA12 overhang radially and 0.1 mm for tape axially. It keeps its original angular span. Specify a precurved, edge-sealed laminate and measure peel resistance, light distribution, thermal paths, edge wear and tolerance to impact. The material model is isotropic 130 GPa and treats the adhesive layer as carbon. It cannot certify a laminated, removable joint.

On the same previous 480 pressure patterns and local 0.75 mm targets at the carbon ends and 159°, the peak falls to 2.403% (247,906 nodes). This is only a comparison. With wheel and frame contact recomputed on 43d0930, the largest sum is 53.20 N at pitch 225° while the largest strain is 2.155% at pitch 285°, |y| 155 mm, 35.7 kg, 0.22 m, 41.22 N total. The hotspot moves to r 241, 200° at a fastener boss under the side plate. The standard grip test on e7701ac gives 2.08%, lowest mode 67 Hz, 1.80 mm at rest behind the rim and 0.06 m tumbled fall height at the model limit. The tumbled case is distinct from a normal landing.

### Nut lands under the side plates

With the continuous track, the four-zone 0.75 mm replay on e7701ac reaches **3.62140%** at r 238, 199°, on 281,111 nodes. This is the same 41.2238 N case as the nominal peak. The boss under the side plate still has a sharp step. Reject that design as well.

The nine bosses per side on f92753b now have a quarter-circle tangent to the land and web. The available radial distance from the screw axis to the inner edge is 234 − 228 = 6 mm. Reserving 0.4 mm at this edge and 1 mm around a hexagon of circumradius 3.275 leaves at most 1.325 mm for a round. A radius of 1.3 mm spans the entire step. The new flat land radius is 4.3 mm, the tangency radius 5.6 mm and the nut floor 1.0 mm thick. This geometry distributes flexure at the boss base without raising the wheel-facing surface. Printing tolerances and the response at the masked nut contact still need to be established.

### Landing results on f92753b

The US Colab recomputed 480 landings with the 653,557-node frame and 87 rim stations. The greatest normal force is 53.201 N, at 225°, |y| 142 mm, soft shell, 39.7 kg from 0.20 m. Both this and the recessed design make contact in 419 cases. Total force drops by more than 1 N in 327 matched cases and increases by at most 0.038 N. The greatest bearing demand is 20.1 kN against 20.4 kN allowed at the inner bearings. This is a small nominal margin.

The critical strain occurs at a different pitch. At 285°, |y| 155 mm, nominal shell, 35.7 kg from 0.22 m, the wheel applies 41.6738 N. The nominal mesh gives 2.27739% at r 240, 200°. Local refinement at the carbon ends and the two earlier concentrations gives **3.59822% at r 239, 200°** on 315,710 nodes. The same load case controls both meshes. The 58% rise is far outside a 5% refinement tolerance. It would take at least a 30.5% reduction from this refined estimate just to reach 2.50%. The physical peak is unresolved. A smooth CAD profile alone cannot justify a pass.

A second Colab replay with the earlier pressure patterns puts the peak at 3.59092% in the same location. The circular fillet changes 3.62140% to 3.59092% under identical forces, under 1% in relative terms. The difference is small compared with the sensitivity to mesh size. The standard grip calculation gives 2.03%, a first mode of 68 Hz, 1.80 mm at rest behind the rim and a model limit of 0.06 m in a tumble. The standard grip and tumble checks pass independently.

### Eccentric support experiment on the cloud

A disk can grow towards the loaded web while preserving both inner tangencies. At −19.5° and 200° on each side translate the boss centre radially by +3 mm and grow each radius by 3 mm. The nut and through-hole stay put. The inner edge stays at r 228.4 and the outer tangent moves from 239.6 to 245.6. A check of all four new pad envelopes against the assembled model found no overlap above 0.05 mm³ in ten bounding-box candidates outside the host, screw and nut. This only tests the added volume at rest.

The [experimental patch](eccentric.patch) is deliberately separate from the CAD candidate. Apply it in a clean f92753b checkout and replay the **original** f92753b loads with the four focus targets below. The 324,371-node mesh gives **3.03480%** at r 237, 200° for the same critical landing. This is down 15.7% relative to 3.59822% at fixed loads and still 21.4% over the limit. No fresh landing forces were calculated for this rejected experiment.

The reported location is about 3 mm from the screw axis, close to the idealised fixed footprint of radius 3.2 mm. Coordinates are rounded. A real pressure distribution under a preloaded nut could move this peak in either direction. Model the nut, bore and bearing surface with separation and slip, then compare measured surface strains on a clamped sector with the model. If the peak persists, test a continuous curved clamping shoe distributing pressure along the arc. Check clearance to the stowed arm and how the shoe can be removed with one sector. Increasing a local radius further has little radial room and gives no evidence about preload.

### Interfaces under load

On both 43d0930 and f92753b the folded front skate sees 73 N at 225°, |y| 142 mm, against a 10 N screen. Zero obstacle reaction requires 2.635 mm more clearance on its current footprint for the selected loads. The two LED leads and both plate edges have zero computed clearance. Initial static fits and a strain pass alone cannot close this issue.

The model assigns 10 N to `skate_tread_F0` by name. Its 520 N exception matches `arm` by prefix. Retain the current failure pending evidence for the actual lateral contact path. The folded outer skate is centred at y 45 mm with half-width 12 mm. Its bearing housing extends to y 29 mm and the clearance envelope reserves 1.5 mm. A simple translation towards the centre has only 45 − 12 − 29 − 1.5 = 2.5 mm available at that section, even before tolerances. The calculated 2.635 mm deficit assumes the same station footprint. Evaluate a narrower tread with a matching core and shaft, or a new folded position, before changing the arm drawing.

For f92753b both plate edges have zero reported margin at r 246, 45° pitch, against 0.5 mm required. The LED leads have zero at 255° and 30° against 1 mm required. Only the extreme force and moment cases at each pitch are checked for these gaps. The code clips the square root of the squared nearest distance minus (0.4 mm)² at zero. This does not measure penetration depth. The leads are treated as stationary even though their clips sit on the moving web. Resolve the lead path with flexible attachment points and check the plate edge with signed surface distances and simultaneous contact before cutting away metal.

### Cold, stiff rim

On f92753b, the second Colab ran `calc_room.hardest` with the nominal shell and a separate cold rim at 2,400 MPa, displaced 0.5 mm towards the wheel and clamped at the root. This checks 24 pitches and two lateral positions for the unloaded robot. The highest total force was 83 N at 300°, |y| 155 mm, including 54 N over 13°. Matching deflection work with the geometrically nonlinear web raised the estimate to 86 N, below the 170 N used in the frame analysis. The diagnostic strain reported at that load is **2.6%** at r 258, 219°, above 2.50%. The cold command judges force alone. Its success cannot establish PA12 safety. Its strain postprocessor uses the linear displacement gradient on the nonlinear solution. Check finite strain and the cold material curve before interpreting this as a physical measurement.

## Evidence map

- Colab session gyra-eu ran both deck meshes on 4123202 and both arm screens on a5528d1. Colab session gyra-us ran the full frame-only calculation on 8866d3b. It passed the frame cases, with peak deck stress 84.6 MPa on the 653,557-node model. This verdict excludes the two arm checks. These frame runs used the recessed carbon track, before the continuous track added about 12 g to the robot. Only the rear deck and screw sweep was repeated on f92753b. The complete frame and arm checks on the final drawings remain open.
- Colab session gyra-us ran the baseline and blended-track landing sweeps, the local carbon-end and arch-end replays, continuous-track comparison and grip checks. Session gyra-eu ran the fresh continuous-track sweep and its refinement. Session gyra-us ran the f92753b landing, refinement and rear deck checks. Session names identify logs, regardless of physical location.
- Cloud ran the two rounded-load comparisons, the CAD builds, fit and motion checks, fastener bounds and unit tests. On b3f0f86, the full assembly check, motion sweep, assembly order and 17 service jobs passed. On f92753b the build, motion sweep, cost and simulation mass comparison passed. The release suite was only partially run. After moving the carbon strip and rounding the bosses, the focused OpenCascade check on f92753b tested 472 bounding-box pairs involving the 12 rim or strip parts, including bonded interfaces except intentional screw engagement. None exceeded 0.05 mm³ of overlap. All eight review STEP shapes passed reimport and volume comparison. The largest relative volume change was below 0.00002%. All 14 tapped deck joints had 7 mm of nominal engagement. The latest local unit suite passed 51 tests.
- CAD f92753b has 1232 parts and 458 screws, mass 35.6027 kg, leaving 97 g to the 35.7 kg calculation limit. Budget USD 13,383 including estimated USD 180 for the channel and USD 24 per carbon arc. The earlier robot was 35.458 kg and USD 13,228. The machining and laminate estimates are not quotes. A new component mass or tolerance can use up this small reserve. The full parts estimate remains above the original USD 5,000 target.

## Reproduction

Use an isolated checkout per revision above and a separate GYRA_KEEP directory for each. For the current candidate use the following from the repository root with the CAD environment active, pypardiso installed and enough memory for a single frame solve. A completed calculation can legitimately exit 1. Save each log and inspect the failed criteria before proceeding.

```sh
python -m pytest -q mk3/cad --ignore=mk3/cad/test_checks.py --ignore=mk3/cad/test_motion.py
# The two standalone programs call sys.exit during import.
python mk3/cad/test_checks.py
python mk3/cad/test_motion.py
python mk3/cad/probe_deck.py
python mk3/cad/probe_deck.py --refine
python mk3/cad/scan_deck.py
python mk3/cad/scan_deck.py --rear
python mk3/cad/scan_deck.py --rear --focus -148.82 50.07 -85.64
python mk3/cad/calc_drop.py --only=frame
python mk3/cad/calc_ring.py
python mk3/cad/probe_landing.py --combined --output loads.json
python mk3/cad/probe_rim.py --sweep loads.json --focus 286 191 --focus 286 -11 --focus 241 159 --focus 241 200
python mk3/cad/probe_landing.py --interfaces
```

The last command includes the cold diagnostic. To run just that calculation as on the second Colab use the following.

```sh
PYTHONPATH=mk3/cad python - <<'PY'
import calc_room as C
pl = C.Frame().flex(C.STN)
H = C.wheels()[0]
H.G = C.rim(H, pl)
raise SystemExit(C.hardest(pl, H))
PY
```

A complete release also requires the full calc_room and calc_drop gates, hardware correlation and fresh verification of the full configuration. Do not waive failed cases or substitute fixed loads for the coupled calculation.
