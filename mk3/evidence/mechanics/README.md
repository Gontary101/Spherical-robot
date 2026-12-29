# Mk3 mechanical baseline

**Engineering model only. Hardware release remains blocked.** No prototype
measurements support these margins. Preserve the stock geometry for comparison
and evaluate each proposed change on a separate specimen.

## Which 35.686 kg assembly?

| Evidence | What it establishes |
|---|---|
| `b30959c` · [mass_properties.json](mass_properties.json) | Empty CAD assembly, 35.68614212725512 kg. Exact file from the 35.686 kg dossier. |
| `be2170f` · [observations.json](observations.json), cad53 | Separate rebuild, 1,261 parts, 454 screwed joints, 35.6861 kg. Centre of mass (0.015, 2.016, −20.314) mm. Agreement at log precision cannot establish identical inertias. |
| `854c76f` · [film sources](../../handoff/film_edition.md) | Picture geometry. The filmed staircase simulation used 35.5804 kg. The later 35.686142 kg replay was a sensitivity study. |

The [mass exporter](../../cad/to_sim.py) reports kg, centres in m and inertia
tensors about each centre in kg·m². Base, wheels and whole robot use the
assembly origin. Arms use their pivots and tips use their axles. The robot row
is a total. The simulation has its own mass table. LC7 sizing uses **35.7 kg
plus 4 kg** payload.

The original Git tree for `mk3/cad` at both `be2170f` and `d8367a4` was
`5f0bd498247e8b4122f80c53d1a1b1373bea19fd`. The cad53 checkpoint was still
working. Six recorded stages passed, including the unloaded sweep, geometry
checks and 114 wheel checks at historical thresholds. The [full procedure](../../handoff/freeze.md)
has 28 stages. The checkpoint contains **no arm calculation or loaded plate
verdict**. The earlier 110-row arm result predates the corrected contact model.
Do not merge passes across revisions.

## What to resolve first

1. **Secure the folded arm.** The fastened rear arm governs at 0.304322 kg·m.
   Require at least 14.927 N·m at the stop under the 5 g equivalent load,
   without pivot friction. The plain Ø8 pin gives 12.865 N·m and the active
   0.30 mm × 45° chamfer gives 11.463 N·m. This third shortfall has no
   exception in the [111-row assessment](../../handoff/load_basis.md).
   The filmed deployment omitted ball–pin contact. Measure retention, opening
   factor ≥ 1.50 and closing factor ≥ 1.10 over the loaded gap range, then test
   escape under impact. [Contact model](../../cad/arm_detent.py).
2. **Resolve both LC7 exceptions.** At 389.457 N vertical and 80 N lateral
   the 61902 trunnion gives 1.465 against 1.50. Demonstrate load sharing on
   the installed pivot or provide static capacity ≥ 2,293.05 N at this load.
   The single 17 N·m clutch gives 1.213 against 1.30 and needs 18.22659 N·m.
   For two 17 N·m units at factor 2, measure a worst share ≤ 60.626%.
   The design52 proposal for two 24 N·m units is unqualified. Verify the
   bonded boss separately with ≥ 11.92 mm effective lap and 0.05–0.08 mm
   projection. [Load combinations and exclusions](../../handoff/load_basis.md).
3. **Check loaded clearance.** In LC8 case 13040 the diagonal drawer gave
   0.04864 mm raw gap at −83.101° in replay. Combining the load with −77.25°
   in a separate sweep produced overlap. Measure mounted output tilt through
   80 N·m, targeting ≤ 3 mrad. Require positive clearance after tolerances.
   For plungers against the plate, a refined local check gave 0.96673 mm
   stowed and 0.88397 mm moving against 0.900 and 0.500 mm. Repeat the
   [loaded plate check](../../cad/calc_plate.py) and measure the functional
   pin pair separately.
4. **Keep 220 mm empty and 200 mm loaded drops unqualified.** In the b30959c
   floating hub study the inner 6910LLU pair missed the 1.50 shock target
   even at ideal sharing in all 480 cold cases. At 55/45 the reported factor
   reached 1.014. Verify bearing loads and actual housing threads before
   impact testing. At K = 0.20 the five W5 M4 screws need ≥ 4.714 mm effective
   engagement for tightening. At 5 mm the impact model requires load fraction
   C ≤ 0.265. [Joint assumptions](../../cad/SNOUT_THREADS.md). The exploratory
   32910XU hybrid also missed its targets at 220 mm, with 2.972 against 3
   and 456 MPa against 449 MPa.

## Deck, rim and folding interfaces

* **Deck.** The [machined 7075-T651 channel](../../cad/body.py) supersedes
  the [formed deck that failed LC5](../../handoff/load_path.md). Rear LC7b
  without trunnion support gave 156.01 MPa on the [refined f92753b
  model](../../handoff/redesign.md#deck) and 158.6 MPa on b30959c (yield
  factor 2.71 against 1.20). Require certified yield ≥ 430 MPa and tensile
  strength ≥ 490 MPa. Check M4 thread stripping and head strength under
  combined loading, then fatigue on the finished channel.
* **Rim force remains open.** On b30959c the 480-field sweep and two
  nonlinear replays gave 239.47 N and 2.092% at different pitches.
  At 297.5° and |y| = 152 mm, between grid points, redistribution gave
  **242.89 N** against the [240 N frame input](../../cad/calc_drop.py).
  Measure assembled runout and impact response. Repeat the [paired frame
  analysis](../../handoff/cold_rim.md) with simultaneous rim and hub loads
  across tolerances. The [2.94% development allowance](../../handoff/pre_render.md#two-different-jobs-for-the-lower-rim)
  covered only the earlier exceptional tilted landing (2.94119% on a discarded
  backing). Keep the 2.50% PA12 screen, repeated-use criteria and force limits.
* **Folding.** The [relieved outer front tread](../../cad/arm.py) avoided
  the earlier [73 N secondary contact](../../handoff/pre_render.md#folded-front-skate-and-loaded-wheel-clearance)
  in the b30959c sweep. Verify the 80 mm crown, 26.5 mm bond radius and
  remaining wall on real stock. Check the [32° front lead](../../cad/sweep.py)
  with ±2° tracking error per arm and reverse the path for folding. The
  separate loaded plate pass at `2e7f77c` leaves detent retention unresolved.

Archived sources for these comparisons are `GYRA-Roulements-35686.zip`
(`jeu/calc/full46-787099d2f0/log/tilted_drop.log`), `GYRA-Rebord-b30959c.zip`
(`README.md`, `room_in_the_wheels.log`) and `GYRA-Charges.zip`
(`cible/plate_under_load.log`). These are earlier studies outside cad53.

## Keep the two detent experiments separate

The detent extract gives nominal torques in N·m (hold, start and opening)
and dimensionless closing factor (foldSF). `film` and `plan` are the plain and
chamfered pins. `essai` uses a special spring and indexed pin at the original
64/76 mm radii. Its estimated lower retention bound of 15.13 N·m depends on
a 0.30–0.65 mm stowed gap. Passage was studied up to 0.75 mm.

The section53 coupon instead centres two Ø10 holes at 63.13/74.58 mm on
**new parts**, with a minimum nominal ligament of 1.45 mm. Local LC7 tube
peaks on the 1.5 mm mesh were 80.33 MPa for stock, 79.81 for this pair
and 134.40 for three staggered blind holes against a 106.7 MPa reference.
The two pairs are within mesh scatter. Reject the staggered layout and
recheck spring, cam and retention for the new pair before changing CAD.
The 15.13 N·m bound applies only to the earlier coupon.

## Verify the record

Run `python3 mk3/evidence/mechanics/check.py` from the repository root.
It checks both retained files by SHA-256. The mass file also matched the
dossier's internal SHA256SUMS at extraction. The observations retain cad53
index fields, state results and final log lines, only the first moments from
`bras.json`, selected nominal values from `bornes.json` and three
`comparaison.csv` maxima. All indexed cad53 file hashes were checked.

The source keys identify external study files and reports. A suffix after
`!` names the ZIP member whose uncompressed bytes were hashed. With originals
available, add `--studies DIR` for the named study folders or `--archives DIR`
for the three GYRA ZIPs. These are byte checks only. They do not rerun CAD,
authenticate the authors or qualify hardware.
