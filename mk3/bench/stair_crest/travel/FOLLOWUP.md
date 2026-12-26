# Follow-up development campaigns

Each campaign repeats all 1,861 development missions and the 180
[sensitivity trials](SENSITIVITY.md) on two hosts. B uses the Haswell
OpenBLAS kernel on an AMD EPYC 7B12. C uses SkylakeX on an Intel Xeon.
Loaded inertia calculations and subsequent motions can differ between
the machines. The two logs are paired by panel and seed. They do not
provide independent populations or a new blind test.

The [revision 30 baseline](CAMPAIGN.md) and later campaigns share the
same geometry, sampled conditions, 2 ms time step, judge and definition
of a crossed edge. In every campaign the launch order prioritises
previously observed problems. The launch list and the canonical
`jobs.json` contain exactly the same 1,861 triples of group, seed and
options. An arrival within limits includes all seven steps and the
thirteen limits. Joint margins and sampled support are additional
checks. Retried departures have one or more counted new attempts,
including protective arm placement when rolling backwards.

## Revision 31

This [reserve controller](RESERVE.md) cleared the first local 180-row
test. It failed on the full cohort and one of the remote delay probes.

| Result | B | C |
|---|---:|---:|
| Proposed | 1,861 | 1,861 |
| Grip refusal | 248 | 248 |
| Started | 1,613 | 1,613 |
| Reached the landing | 1,612 | 1,613 |
| Reached the landing within limits | 1,611 | 1,612 |
| Retried departures | 177 | 182 |
| Nonpositive joint margin | 1 | 0 |
| No positive vertical group at some point during the last ascent | 1 | 1 |
| Within limits on the separate 180-row panel | 180 | 179 |

- On `guided/33601` in B the robot rolled back one riser and finished
  with five steps completed. The rear joint exceeded its upper travel
  by 16.103 mrad. The filtered front axial load reached 1,295.47 N.
  Nine other checks failed. The same draw completed inside limits on C.
  Stop code 10 is outside the historical fall codes 1, 2 and 4.
- On both hosts `history/33492` reached the landing, with 0.197743 mm
  of excess roller compression against 0.150 mm allowed.
- On both hosts `history/33484` had **two** separate 6 ms gaps without
  a positive vertical reaction group during the seventh ascent, starting
  at 28.474 and 28.554 s. The duration indicator measures the longest
  gap. It does not report the number of such gaps.
- The [10 ms delay trial](BRAKING.md) on `pair/37242` failed the
  compression limit on C. This input is outside the nominal range.

The [full-flight scan](SUPPORT.md) gives 516 and 499 intervals without
a positive vertical group during active ascent, affecting 396 and 385
departures respectively. All were between 2 and 8 ms and outside dual
commands. In a separate event on B, **after** the rollback of
`guided/33601`, all 18 components of the six measured force vectors
were zero over 27 consecutive samples from 36.272 to 36.326 s. The
axle moved 16.007 mm backwards and 0.061 mm upwards. Both tips were
in state 2 but the active crossing had already ended. At the next
sample the wheel group contributed 87.82 N upwards.

The full record matters for assessing a failed climb. The file
`outside.py` in the archive scans all intervals without a positive
group extending past 300 ms that were not entirely in active ascent.
Its 300 ms cutoff separates the initial settling for this report.
The raw support files retain every interval including initialisation
and refusals. The single later 54 ms event was reproduced on a local
Haswell-kernel run matching every recorded score and support field.
The axle displacement alone does not determine centre-of-mass motion.

### Verification

For `GYRA-crest31-campagnes.zip`, SHA-256
`65b16913c802782da0369f54ebfab572bedf444ea47759f030759469fbd6e162`,
run the following from the extracted directory with Python 3.13,
NumPy 2.5.3 and the repository path in GYRA.

```sh
sha256sum --quiet -c SHA256SUMS
python -B verify31.py
python -B "$GYRA/mk3/bench/stair_crest/travel/build_scan.py" rebuilt --revision 31
python -B receipt.py bench.zip rebuilt >receipt-repeat.json
cmp receipt.json receipt-repeat.json
```

The packet verification checks each common simulation file against the
build, including the instrumented worker renamed to `worker.py`. It
also verifies the two list digests and their permutation, and pins the
six study files. The archive documents independent re-execution from
empty working directories. Retain any discrepancy on a new run.

The [historical safety decision](../../../handoff/stairs.md) and the
[hardware limitations](HARDWARE.md) still apply to all revisions.

## Revision 33

The [normal approach guard](DESCENT.md) and
[braking projection](BRAKING.md) addressed the four targeted
regressions of revision 31. The 180 perturbations all passed on
both hosts, including the 10 ms extrapolation. Two different
failures appeared on the seven-riser cohort.

| Result | B | C |
|---|---:|---:|
| Proposed | 1,861 | 1,861 |
| Grip refusal | 248 | 248 |
| Started | 1,613 | 1,613 |
| Reached the landing | 1,611 | 1,611 |
| Reached the landing within limits | 1,611 | 1,611 |
| Retried departures | 192 | 188 |
| Nonpositive joint margin | 1 | 1 |
| No positive vertical group at some point during the last ascent | 0 | 0 |
| Within limits on the separate 180-row panel | 180 | 180 |

The [two failure analyses](REACH.md) agree with the B scores and
support records. Both hosts gave the same verdicts on all 1,861
proposals. On `pair/37102` two placement timeouts prevented the
seventh ascent. On `pair/37396` the robot started to retreat on the
last ascent, rolled back over a previous edge and exceeded the rear
upper limit by 18.732 mrad. It finished with five completed risers.
Nine of the thirteen checks failed, including both root loads.
Neither stop code 10 is counted by the historical fall indicator.

There were 515 and 481 intervals without a positive vertical group
in active ascent, affecting 391 and 377 starts. All were on risers
two to six, with durations of 2 to 8 ms and none under simultaneous
arm placement commands. After the rollback on `pair/37396` the
full-flight scan found six further intervals of 10, 22, 26, 24, 56
and 10 ms on both hosts. The active-ascent measure excludes them.
The absence of a seventh-riser interruption in that measure cannot
establish a successful climb.

On each host 13 departures had a seventh-riser front interruption
lasting at least 18 ms during dual commands. The longest remained
32 ms on `history/33052`. The available reactions fell short of the
weight impulse by 5.621 N s on that interval.

### Verification

For `GYRA-crest33-campagnes.zip`, SHA-256
`497798048b14b8c2f8b99e92be44f031dd3e325c041760415bdebe6a2adf9e3a`,
use the commands below from a fresh extraction. The replay comparisons
include the fourteen regression trials and the two failed missions.

```sh
sha256sum --quiet -c SHA256SUMS
python -B verify33.py
python -B "$GYRA/mk3/bench/stair_crest/travel/build_scan.py" rebuilt --revision 33
python -B receipt.py bench.zip rebuilt >receipt-repeat.json
cmp receipt.json receipt-repeat.json
```
