# Guided seam and motion study

The tests and release decision below apply to the intermediate 35.5804 kg assembly. See [the current handoff](../../HANDOFF.md) and [delivered film](film_edition.md).

Development only. **Keep the full film blocked.** The integration branch combines geometry and experimental control probes. The motion runs from earlier checkpoints cannot qualify a continuous recording with the new masses. Do not mix the monolithic sensitivity geometry, the working two-part arch and the archived film robot.

## Drilled plate and laminated guide

The 244.5 mm plate radius locates both the turned blank and the bearing area in the ring model. The slots keep their separate 246 mm service reference. A two-pin overmould is a single installed part with a volume-weighted mass. Its internal regions remain separate in the tooling model. The duct opens along its length. A 70 µm film is bonded to the two 0.20 mm lands after placement. See [process and tolerances](../cad/LED_FLEX.md). A partial STEP with 39 solids reimports with relative volume change 9.63 × 10⁻⁹. It excludes fasteners, wheel, arms and internal tooling.

A 0.12 mm offset on both faces in the bulk collision solver inverts the 0.07 mm cover. The original tube and separate inserts left eight components blocked. The split guide and overmould left three with bulk offsets. For pairs of ribbon and guide parts the new meshing tolerance is 0.002 mm, the face offset 0.008 mm and the step 0.020 mm. The bounding-box test and fitting allowance use that same smaller offset. The nominal channel has a separate geometric insertion argument. The mesh checks include false-direction tests on both hands. The fine resolution is local to these sliding pairs and is not a micron-level guarantee on chassis interfaces.

The build has 1,249 parts, 458 screwed joints and an estimated mass of 35.5804 kg. Full geometry, wiring (44 connections), mass-table tolerance and the arm and mast sweep pass. Nine items have no quote. Closing the cap without excess adhesive, contact resistance, insulation, fatigue and actual return force all require physical validation.

The fine solver on the identical cached build found 340 main assembly moves and zero stuck pieces. It treats 29 multipart purchased items as delivered and excludes the deformation needed by 44 snap pairs. A mesh pass is necessary but does not demonstrate manufacturing order in a real jig. The geometric checks and the motion proof used the same geometry. Their CAD source manifests differ only in sequence.py.

## Landing response

The old stationary interpretation of the harness gave ten clearance flags. The revised model advects the guide, saddle and lead with the interpolated web, checks them against the whole wheel including rubber, and excludes these co-moving pieces from the list of immobile backing stops. This is a hypothesis about the attachment. It cannot resolve dynamic peel, pinch or slip. Restoring the physical support radius also changes the load vectors. The old scalar proxy and the new vector fields must be kept separate.

The final 24 pitches × 5 lateral offsets × 2 shells × 2 mass and height combinations gave 480 solutions at 87 stations. The selected force and moment extrema give 48 assembly checks. The worst reported clearances are 1.50 mm on the guides, 1.71 on caps and leads and 1.72 on the saddle against a 1.00 mm screen. The largest bearing reactions are 20.1 and 8.9 kN against 20.4 and 11.2. The fine run at seven focus points consumes the same station file byte for byte. It reaches 2.05326474% by a direct solve at r247, −161°, with 121.6274 N at pitch 285°, |y| 155 mm, nominal shell, 35.7 kg and 0.22 m. This is below 2.50%. The earlier 2.94% owner concession applies only to the earlier exceptional tilted drop.

The slider model integrates the signed arc-length change under proportional loading. Its travel is within [0, 0.767046] mm on L and [−0.011037, 0.589444] mm on R, to the displayed precision. With 0.030 mm setup, 0.050 mm reserve and a differential expansion assumption of 80 ppm/K over 60 mm and 40 K, the useful range is [−0.128, 0.968] mm. Both hands pass all 480 cases. No transient overshoot is modelled.

Cold contact remains separate. With a 2,400 MPa modulus, 0.5 mm build offset and clamped root, the 48 nominal-shell cold calculations peak at 235 N at 300°, |y| 155 mm. The nonlinear stretch correction gives 233.11 N and a reported 2.8% strain. The 170 N used as the frame load is insufficient. Raising the test input to 240 N subjects the frame to a larger load. The material criteria are unchanged. The two hub states in the frame comparison are those of calc_drop, not the simultaneous measured wrench at each station. Ten angular supports at r267 cannot bound all possible load distributions.

## Reproduction

From the repository root with the CAD environment and its sparse solver installed, run the following separately and record each return code.

```sh
python mk3/cad/probe_feed.py --output fields.json
python mk3/cad/ribbon.py fields.json --out travel.csv
python mk3/cad/probe_rim.py --retain --sweep fields.json --focus 286 191 --focus 286 -11 --focus 241 159 --focus 241 200 --focus 248 198 --focus 239 -19.5 --focus 234 199
python mk3/cad/probe_cold_frame.py
python mk3/cad/test_motion.py
python mk3/cad/test_checks.py
python -m pytest -q mk3/cad --ignore=mk3/cad/test_motion.py --ignore=mk3/cad/test_checks.py
```

The two standalone scripts use process exit codes. The cold ring call is in the evidence archive as phase3/cold.py, run with PYTHONPATH=mk3/cad. The independent two-sided billet patches apply to commit 6463ed0 in a separate checkout. The single-side probe_monoblock keeps the opposite plate and inertia unchanged and is not the bilateral test.

## Motion and film

The skating bound rescales candidate twists before rollout. The limit is on the norm of the reverse component and the lateral component at the enclosing roller locations. The forward rolling component is free. Curvature is preserved on each command ray. This convex restriction survives averaging but does not bound actual ground impacts. A recorded-load failure now vetoes the mission score. The optional café policy uses current actor states. A time reparameterization bounds each Cartesian movement during a live join. The 400–450 s restart has 3,001 recorded samples, no actor overlap in the specified test and maximum reported speeds of 1.15 and 1.20 m/s. It still ends at mission step 9.

For a trusted checkpoint, use the local simulation environment. For a fresh run omit the checkpoint argument. Recordings from resumed windows have new counters and filters and are ineligible for final use. The full historical run had 66 excursions. The probe exit code tests loads only. Inspect the score, touches and actual progression separately.

```sh
python mk3/autonomy/probe_skate_speed.py --checkpoint daily_round_0400.state --until 450 --limit .35 --actor-clearance --recording cafe.json --out metrics.json
python mk3/demo/world/actor_clearance_check.py cafe.json --out review --recorded-window
GYRA_MK3_MAPPED=1 python mk3/demo/film/probe_getup.py mk3/out/mass_properties.json
python mk3/demo/film/preflight.py
```

The new CAD masses in mapped C7 cold starts at 99°, 100° and 101° give 2,782, 2,923 and 2,904 N on the left wheel against 2,180 N. All stay in recovery, including the 100° extension to 12 s. The [stair witness](stair_viability.md) and [tracking diagnostics](follow_safe.md) remain open. No manual replacement of missing sensor evidence, shortened edit or new approval is implied.

## Meaning of the supplementary studies

The final 0.25 m/s setting passes all five targeted load screens (270 s with 32 historical crossings). It reduces distance over the five starts from 96.968 to 89.388 m, retaining the same end step indices. This comparison uses restarted windows of the earlier mission and was selected after seeing the results at 0.35 m/s. It cannot certify mission success. The policy is off by default.

The archive contains both failed and successful solver runs. The first cold frame reduction omitted the flange pads, failed before any verdict and was discarded. The replacement probe calls the standard D.loads with the complete support basis. Refer to rated-check.log. The build, sequence, contact and strain filenames are openfeed, microseq, finalfeed and finalfine respectively. The 480 vectors in finalfine-loads.json have the same digest as finalfeed-matched.json. All branch patches use 6463ed0 as a base.

## Restarted windows

Ten windows at 0.35 m/s cover 500 distinct seconds in 505 simulated seconds. Their union includes 63 of 66 historical crossing events. The other three occurred at 1219.452, 1278.848 and 1293.144 s. The two counters at 831.644 and 831.650 s are nearly simultaneous. Do not equate crossings with independent collisions. The 0.25 m/s runs are separate development probes selected after seeing the results.

| Interval, s | Historical events | 0.35 m/s | 0.25 m/s |
| --- | ---: | --- | --- |
| 150–190 | 1 | 0 / 62.446 / 15.024 | 0 / 53.806 / 13.41 |
| 250–285 | 3 | 0 / 52.903 / 13.136 | untested |
| 300–345 | 3 | 1 / 103.068 / 16.339 | 0 / 50.296 / 15.273 |
| 400–450 (traffic changed) | 7 | 0 / 66.595 / 7.276 | untested |
| 450–485 | 3 | 0 / 47.725 / 5.618 | 0 / 52.573 / 5.499 |
| 550–600 | 14 | 0 / 63.018 / 20.592 | 0 / 56.616 / 20.593 |
| 600–640 | 10 | 0 / 63.121 / 13.345 | untested |
| 650–705 | 6 | 0 / 67.64 / 22.854 | untested |
| 700–755 | 5 | 0 / 53.778 / 18.212 | untested |
| 800–900 | 11 | 2 / 82.512 / 39.395 | 0 / 56.686 / 34.613 |

Cells give number of counter crossings / peak front lateral force in N at 15 Hz / distance in m. The force limit is 80 N. In the 0.35 m/s series, 300–345 s and 800–900 s failed. Segment lengths and actor interactions can change with control. The pose, map and obstacles outside these time windows were not re-simulated continuously. A zero event count does not imply mission completion.

## What the extra structural calculations establish

The supported frame passed all 30 cases at 170 N and all 30 at 240 N. At the higher input the minimum reported factor was 1.32 (requirement 1.15), and the smallest reported 1,000-cycle reserve was 1.47. The 2.8% cold local result remains unresolved. Increasing the load on the frame does nothing to improve the cold material behaviour of the printed part.

The separate bilateral monolithic arch experiment used a 244.5 mm plate, a 2 mm ledge, R3 inner joins, R1.25 end roots and an 8.4 mm central web. The 0.75 mm mesh (1,308,576 nodes) gave 277.141 MPa on LC7 and 321.582 MPa on LC7b for the worst of two arm angles each, corresponding to factors of 1.552 and 1.337 against 1.50 and 1.20. The R5 attempt failed to construct a usable solid. The experimental crown4 patch applies separately at 6463ed0. Four contact states alone cannot qualify the part. The delivered STEP retains the separate tube.

## Driving without ground support at the tips

The 0.25 m/s roller restriction concerns supported turns only. Over the five restarted windows, recorded forward speed exceeded 0.25 m/s on 65.83% of 16,203 samples and reached 0.903 m/s. See [two-wheel mode](free_roll.md) for a separate experiment, [upright envelope](attitude.md), [arm passage](arms_clear.md) and [basis of the load checks](load_basis.md). Clearance from the floor does not imply clearance from pedestrians or sensor sight lines.
