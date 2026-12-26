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

## Revision 35

The [reach test and projected braking distance](REACH.md) were
developed against the failures above. Both hosts passed the historical
judge on every departure. A measured grip below 0.66 still prevented
248 attempts on each host. The sensitivities, including the 8 and
10 ms delay extrapolations, all completed within the same limits.

| Result | B | C |
|---|---:|---:|
| Proposed | 1,861 | 1,861 |
| Grip refusal | 248 | 248 |
| Started | 1,613 | 1,613 |
| Reached the landing within limits | 1,613 | 1,613 |
| Retried departures | 188 | 181 |
| Nonpositive joint margin | 0 | 0 |
| No positive vertical group at some point during the last ascent | 0 | 0 |
| Within limits on the separate 180-row panel | 180 | 180 |
| Retried on the 180-row panel | 16 | 11 |

All 500 historical departures and all 1,113 using the guided masses
completed. Retry counts differed on 59 paired departures. Of the 180
sensitivity pairs, 63 had identical trajectories and 19 differed in
retry count. Swapping the inertia representation between processors
reproduced the other processor's nominal trajectory on all nine
controls. These hosts test the same draws and a successful retry can
include lowering the arms during reverse motion.

The smallest upper-stop margins were 2.245 and 2.184 mrad at the
front, 14.334 and 14.413 mrad at the rear. The minimum rear margin on
the separate sensitivity panels was 6.671 mrad. Both main campaigns
reported peak filtered axial loads of 565.73 N at the front and
541.04 N at the rear. The rear load on `history/33677` rose from
473.46 N on revision 33. The [transient analysis](TRANSIENT.md)
shows how the contact law, time step and load sharing affect these
figures. In one tested variation the calculated trunnion margin
relative to the assumed static rating was just 6.3%.

### Reaction coverage

The [support scan](SUPPORT.md) found 518 and 491 intervals without a
positive vertical group during active ascent. They affected 395 and
383 starts. All were between 2 and 8 ms on risers two to six, with
six 8 ms intervals on each host. None occurred under simultaneous
arm support commands. Beyond initialisation, no such interval extended
outside active ascent. On the sensitivity panels 66 and 71 rows had
intermediate interruptions, again up to 8 ms.

During the seventh ascent, every departure had some front unloading
under simultaneous arm commands. The longest interval per departure
had a median of 4 ms and a nearest-rank 95th percentile of 8 ms.
There were 17 departures with intervals of at least 18 ms on each
host. All 17 had a negative net vertical impulse on the longest
such interval after including gravity. The largest deficit on
`history/33052` was 5.621 N s over 32 ms, with 36 ms of front
unloading in total. The wheels and rear rollers remained in contact.

One rear release command was recorded on every departure. Median
sustained wheel support began 64 ms before that command. The wheels
were unloaded at release on `history/33484` and `guided/33484`
on both hosts. Their vertical reaction returned 6 ms later.

### Rear recontacts

The last positive vertical rear reaction ended at most 18 ms after
release on revision 30. Values above 20 ms on 35 prompted exact local
replays of seven paired draws on B and C. The 20 ms query is for
diagnosis only. It misses possible recontacts that produce no positive
vertical force at all. The original campaign judge is unchanged.

| Draw and host | End of first support, ms | Return of force, ms | Final vertical sample end, ms | Peak on one roller, N | Horizontal impulse, N s | Least upward force at wheels, N |
|---|---:|---:|---:|---:|---:|---:|
| history/33642 B and C | 8 | 350–426 | 384 | 148.70 | −1.143 | 297.50 |
| pair/37190 B | 8 | 406–444 | 436 | 57.03 | −0.254 | 250.80 |
| guided/33642 C | 6 | 356–386 | 382 | 105.91 | −0.598 | 304.71 |
| fresh/35052 C | 8 | 356–418 | 388 | 119.66 | −0.851 | 277.13 |

Times are relative to the rear release command. In each case the
60 ms after release include complete unloading of both rear rollers.
A later collision on a single roller resists forward travel. Positive
vertical reaction of the rear pair is at most 0.535 N during the
late contact. The last positive sample can precede complete loss of
force by 42 ms. The two high-pitch 33642 replays touch the sixth
riser face. The 37190 and 35052 replays also touch the 9 mm rounded
nosing in the same step. Their box and cylinder primitives contribute
together for 6 and 36 ms respectively. The simulated sphere on a ball
joint cannot resolve the surface and snagging behaviour of real
omnidirectional rollers.

These five contact histories were independently reconstructed from
the initial poses using the applied torques. The contact locations,
individual surface normals and summed forces are in the archive.
The checks of the scores and support measures match on all fourteen
local replays from fresh compilation caches. On `fresh/35052` a
separate C process with an existing compilation cache changed 21
numeric values in the score and 35 in the support summary. The
largest deviations were about 4.97 µJ and 4.39 × 10⁻¹¹ N. The full
differences remain in `warmC`. This trial alone cannot establish
the cause of that numerical drift.

The [paired retraction tests](RETRACTION.md) examine the effect of
additional torque after the final release on these contacts and loads.

### Independent campus take

The 33001 shot uses a surveyed, unladen simulation on the campus.
It differs from the noisy benchmark row with the same seed. The new
release in `GYRA-33001-crest35-post.zip`, SHA-256
`7425072cec78d7130bf5e1ed9ee7a4962ffe3a8c909d496fcd57d892f595b5ea`,
uses the campus code at `15cefa213981ba3263fc3c957d9dc4b1a5ca2b44`.
The raw archive and all 16,607 commands agree exactly with the
earlier 35 take. Only the screen and manifest digests changed in the
recording. The film evidence covers 19 to 29 seconds at 24 frames
per second. The capture audit's automatic end window is separate.

### Verification

For `GYRA-crest35-campagnes.zip`, SHA-256
`ae2394b34251bb5e11e73ab70aa24241a3f44770be84212766d139f3c8a98de8`,
use the commands below from a fresh extraction. The archive's
`CONTACTS.md` also gives the commands for the separate flight replays.

```sh
sha256sum --quiet -c SHA256SUMS
python -B verify35.py
python -B "$GYRA/mk3/bench/stair_crest/travel/build_scan.py" rebuilt --revision 35
python -B receipt.py bench.zip rebuilt >receipt-repeat.json
cmp receipt.json receipt-repeat.json
```

### Rear recontacts after withdrawal

The [local load and momentum study](RECONTACT.md) supports keeping
the simulated take. The separate manufacturer brief identifies the
plate, bearing, roller and actuator tests still needed before
hardware use. No passive warning was connected to the pilot.
For the local replays, CSV signals and French test brief use
`GYRA-crest35-contacts.zip`, SHA-256
`0ba0ea432f1ea9fa452c07411f84a53e1adc08e3e2117892ea88de7f5be1af05`.
