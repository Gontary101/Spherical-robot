# Front support on a surveyed flight

**Bench only. Keep stair service and the final film blocked.** This is an isolated successor to [first-notch calibration](stair_datum.md). The three failures on the guided nominal table clear. Independent draws, sensor perturbations and historical mass variation expose other failures.

## Reproduce

From the repository root, use a fresh directory per command, Linux and the project environment with Python 3.13, MuJoCo 4.2.0, Numba 0.68.1 and NumPy 2.5.3. Start with a clean environment without optional simulator overrides.

```sh
python mk3/bench/stair_campaign.py /tmp/mk3-targets --workers 2
python mk3/bench/stair_campaign.py /tmp/mk3-before --panel paired --datum --workers 4
python mk3/bench/stair_campaign.py /tmp/mk3-after --panel paired --workers 4
python mk3/bench/stair_campaign.py /tmp/mk3-independent --panel holdout --workers 4
python -m pytest -q mk3/bench
```

The runner writes results.jsonl. Compare by seed. Require reason 0, seven steps and no issues. Count grip refusal 12 separately. The optional builder command `python mk3/bench/stair_transfer.py --support /tmp/mk3-source` only materializes the simulation. It verifies the complete controller hash after each patch. The archived C6 controller, approval checks, actuator limits and mission software are unchanged.

The inputs use C6 contact geometry and the 35.5804 kg nominal guided assembly inertia table with cargo in low drawers. The controller still assumes 35.3 kg. No high-cargo, descent or production claim follows. Seven steps have nominal rise 128.6 mm and tread 320 mm with ±5 mm jitter. The initial edge is fixed. The five paired seed blocks start at 33000, 33200, 33400, 33600 and 33800 and contain 123, 127, 127, 108 and 143 draws. The second and fourth use 4 kg cargo. The last uses a wider friction range. Do not mix these results with the older variable-mass experiment.

## Why the first transfer failed on 33277

Both arms were commanded standing. As the body pitched up the front pivot rose and moved back, consuming more horizontal reach than the axle gained. The controller estimated 41.34 mm of room on the third flat at planting. Actual room was 1.90 mm. Let P = 0.185 m, L = 0.400 m, r = 0.040 m. For the estimated axle position (x, z), calibrated pitch φ, pitch rate ω and next flat height H,

    h = z + P sin φ − H − r
    a = sqrt(max(L² − h², 0))
    X = x + P cos φ + a
    Xdot = vx − P sin φ ω − h (vz + P cos φ ω) / max(a, 0.08 m)

Using X at planting minus its current value cancels a constant horizontal error on the next edge. This does not cancel pitch, displacement or height errors. During interior dual-arm commands after step one, with initial pitch at most 0.15 rad, filter Xdot over 20 ms. Once loss reaches 5 mm, extrapolate its growth for 60 ms. For each millimetre above a forecast 20 mm, transfer 4 N of vertical demand from front to rear up to 50 N, converted through the two horizontal lever arms. This reduces the nose-up moment. These thresholds and gains are experimental. The actual reactions depend on motor delay, friction and compliance.

During the critical crossing, longest front contact loss fell from 82 to 6 ms. Peak separation during the two six-millisecond gaps was 0.218 mm or less. The controller released the rear at 11.536 s with positive angular momentum margin, compared with 11.720 s and a negative margin previously. The original upper-edge strike and impact on the lower tread disappeared. The new flight took 37.930 s with zero retries. An independent torque replay matched all 18,966 rows and 3,079 contact records for the reach-only and combined experiments. Continuous support remains unproved. On the final step the longest gap with both arms commanded standing increased from 34 to 82 ms, with 6.50 mm of clearance before rear release.

For six measured paths of 300 samples each, a Tesla T4 evaluated 61 friction coefficients and 129 nose angles per sample, 14,164,200 states in all. Relative to the nose center, the roller locus is (−0.049 sin β, 0.049 cos β) in metres. A purely vertical reaction requires β ≤ atan μ. At μ = 0.705 the worst best-case reach margin over the first 600 ms changed from −4.94 to +4.09 mm. An independent NumPy evaluation matched the sampled margins within 1e−8 mm. This is a geometric feasibility check on recorded paths. It cannot certify force balance or uninterrupted contact.

## Initial contact with the second tread

33027 and 33504 hit before the first settled notch, so pitch calibration cannot protect that approach. A wide first span alone was insufficient to diagnose it. A first design triggered above 339.9 mm, fixed the three targets and lost 33111, 33309 and 33887. Individual replays isolated two landing effects and one interaction.

The retained experiment applies approach braking only when the map indicates both an unusually long first span and an unusually low second flat. The surveyed upper span is (320 + 5) × 1.03 = 334.75 mm including scale. The lower height is 2 × 128.6 − 5 = 252.2 mm. These bounds apply to this fixture only. The estimates on the two paired cases lay just 0.62 and 0.42 mm below the height cutoff. This choice was informed by the failed runs. It is sensitive to survey errors.

With the nose dipping, a raised arm near the estimated edge, and vertical Jacobian J = L cos(aF) above 0.10 m, use the measured tip speed vF = vz + P cos φ ω + J(ω − qdot). If vF is below −0.20 m/s the gravity-compensated rate command is gF + 16(vF + 0.20)/J. Limit this added brake command at −40 N m and preserve stronger braking. A speed target does not guarantee delivered speed.

| Draw | Measured quantity | Datum | Support | Screen |
|---|---|---:|---:|---:|
| 33277 | Front root, axial, 100 Hz | 1291.80 N | 133.55 N | 600 N |
| 33027 | Excess roller compression | 0.1824 mm | 0.0115 mm | 0.150 mm |
| 33504 | Excess roller compression | 0.2495 mm | 0.0249 mm | 0.150 mm |
| 30387, supplemental | Excess roller compression | 0.3414 mm | 0.0562 mm | 0.150 mm |

## Extent of the result

- Paired guided mass study, 628 draws. Both policies refused the same 48. All 580 starts reached the top. Compliant arrivals increased from 577 to 580. Each policy needed at least one retry on 37 draws. Worst new front and rear axial peaks were 405.38 and 439.42 N. Peak excess was 0.13613 mm on 33699. The 14 selected supplemental cases also passed, nine overlap with the paired set.
- Independent guided draws 35000–35199, fixed controller, friction 0.66–0.75. Nine refusals, 191 arrivals, 190 compliant. On 35073 the rear link struck the third nose during ascent of the fourth step. At release, estimated clearance was 30.30 mm versus 8.55 mm true. A 6.87 mm edge error and 17.04 mm travel shortfall added. The violation peaked at 1.450 mm at 19.254 s. Both controller histories were identical. The unobserved clearance error needs its own bound before another release change.
- Sensitivity on seven selected draws. Repeat the nominal case, shift speed scale by ±0.005, friction by ±0.02 and height bias by ±2 mm within the original ranges, and set delay to 4 and 6 ms. These 63 runs per controller include repeats at the bounds. Three refusals, two stops and 58 arrivals on each. Compliant starts rose from 42 to 57 of 60. With scale reduced by 0.005 on 33277 the body-contact violation increased from 1.057 to 1.840 mm. Adding 2 mm to height bias stopped both versions on 33309 and 33887.
- Historical variable mass, 628 draws, 128 refusals and 500 starts. The earlier rear timing experiment produced 498 arrivals including 481 compliant, two stops and no fall. The new experiment produced 499 arrivals including 488 compliant, and **one lateral fall** on 33236 at 39.732 s with a 2686 N tread peak. Nine formerly compliant rows fail. The two policies also differ in retreat and pitch calibration. The aggregate increase cannot justify deployment.

A four-way replay of all twelve failing historical draws preserved the recorded bench scores for the combined variant. On 33236, the preceding datum variant and both individual changes reproduced the same fall time and peak scores. Among these twelve draws, 33069, 33492 and 33898 passed with datum and failed with reach transfer alone. Draw 33221 passed with datum and failed with landing control alone. This subset cannot estimate performance over all historical draws for the datum policy.

## Release decision

Keep the variant isolated. In addition to these robustness failures, four of eight separate kinematic mission checks failed (follow, turn, cross and provisional). The film inventory still reports no live frames. It requires a frozen assembly, consistent mass tables, scenes, current recordings and verified motion and loads. No release criteria were waived.
