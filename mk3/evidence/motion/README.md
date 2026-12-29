# Mk3 motion and mission evidence

These are simulation results. Use the corrected [b30959c CAD table](../mechanics/mass_properties.json) for new comparisons. The historical identifiers below refer to the source revisions used for the experiments.

| Inertia table | CAD kg | Compiled robot kg | Campus controller input including 1 g empty payload body, kg |
| --- | ---: | ---: | ---: |
| 5f3bf4d, earlier | 35.580425 | 35.5804 | 35.5814 |
| b30959c, corrected | 35.686142 | 35.6860 | 35.6870 |

The body masses, centres and tensors changed together. The results cannot isolate total mass as the cause. The film retains its original takes.

## Cooperative following fails on the corrected table

[Campus33](../../handoff/campus_take.md) starts at the café. Each full run has four waypoints and a 230 s budget. Mission seed 0 stays fixed. The suffix in `full-N` identifies the depth noise setting. The three columns share a scene.

| Archive and variant | Depth 0 | Depth 1 | Depth 2 |
| --- | ---: | ---: | ---: |
| Guide33, earlier | 4/4 in 217.9 s | 4/4 in 213.3 s | 4/4 in 213.3 s |
| Guide-Inerties, corrected | 0/4 | 0/4 | 0/4 |
| Guide-Delai, earlier, expiry first | 3/4 | 3/4 | 1/4 |
| Guide-Delai, corrected, expiry first | 4/4, wrong person | 3/4 | 3/4 |

* **Acquisition.** All three corrected baseline runs abandoned the order at 25.1 s with zero fresh detections of the selected guide in 252 scans through 25.2 s. The depth 0 diagnostic in `Guide-Inerties/rapport.md` suggests a mechanism. At 2.6 s provisional track 16 received a measurement after 400 ms because the 350 ms expiry check followed association. Track 4 stalled at 27 observations and disappeared at 3.0 s. The replacement at 3.9 s was 3.031 m away, outside the 3 m selection radius.
* **Transfer.** Moving expiry ahead of association failed all six trials. At 203.2 s in the corrected depth 0 run, the replacement track's origin was 0.579 m from the last guide position, inside the 0.6 m gate, although its centre was 1.820 m away. The memory rule had discarded evidence from seven simultaneous observations over 0.8 m apart because it also required origin separation over 1.5 m. The evaluator counted 200 consecutive wrong associations. The last measurement was 4.4 s old at arrival. See `Guide-Delai/garde.md`.
* **Recovery.** The veto led to a hold at 203.35 s. A new order at 204.7 s failed to reacquire the guide (Guide-Reprise). The run ended at 230 s with zero wrong associations and 3/4 waypoints. Separate room trials (Guide-Retour) passed 12/12 oblique departures and 0/6 straight departures. Scoring the same six slant runs with the designated person labelled an impostor produced six failures. These were counterfactual labels, with identical sensor data. Allowing suspension on the same straight cases recovered 1/6 (Guide-Suspension).

Require 4/4 with fresh, correct arrival observations, zero identity errors, contacts or falls on independent scenes. Stop on conflict and require explicit reauthorization before resuming.

## Downhill control and braking

The [night patrol pair](../../slam/SWEEPS.md) on corrected inertias reached 2/5 goals each in 240 s. Oriented faces reduced horizontal error p95 from 49.63 to 11.62 mm. On the 8° descent speed peaked at 1.179 and 1.160 m/s for commands of 0.500 and 0.496 m/s respectively. Each log had eight consecutive samples above 0.50 m/s at 10 Hz. Synchronize speed, command, brake torque, contact and slip at 500 Hz before attributing the overspeed.

On the empty, dry, level reserved lane at a 2 m/s target, maximum axle travel after the 35 s brake request was 9.307 m for the film and 9.315 m with corrected inertias and old coefficients. With recalculated coefficients, the reference and [service brake](../../bench/getup_power/BRAKING.md) shared 17,501 rows through 35 s. Service braking reduced travel from 9.310 to 7.822 m and time to remain below 0.02 m/s from 13.442 to 7.796 s. One of eight sensitivity cases failed. At the lower rolling resistance limit the last-second peak was 26.4 mm/s. At the upper limit only 0.0013 N·m of drive margin remained. Emergency stopping remains unverified.

## Guided stairs

Both unladen [35B runs](../../bench/stair_take/INERTIAS.md) completed seven risers. The corrected run lost all contact for 4 ms on riser four, outside the film excerpt. On riser seven the longest front unloads were 6 and 10 ms respectively for film and corrected runs. Minimum total vertical reactions remained positive at 101.94 and 131.53 N at the native 2 ms step.

Film-only branches with recorded commands held within each update and 31.25 µs integration steps lost all normal force after arm release for 7.34375, 6.96875 and 5.625 ms from starts at 26.678, 26.680 and 26.682 s. The middle branch retained geometric contacts throughout. Investigate rear riser penetration and repeat with closed-loop control at finer resolution before claiming continuous support. See [development trials](../../bench/stair_crest/travel/FOLLOWUP.md) for admission limits.

## Provenance

[records.json](records.json) preserves selected fields and SHA-256 of each original ZIP. Short names above omit `GYRA-` and `.zip`. [check.py](check.py) specifies member paths and selection. From this directory run `python3 check.py` with Python 3.11+ to check the extract digest and the adjacent mass table when present. Add `--archives DIR` to compare all eleven original ZIP hashes and re-extract the data in memory. The archives are external. Neither check reruns physics or validates the narrative independently.
