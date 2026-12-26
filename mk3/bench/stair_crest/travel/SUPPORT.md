# Seven-riser support audit

The original `meter.py` measures reaction intervals on the last riser
and travel margins throughout the run. The separate replay retains the
same controller, world, jitter, loads, actuator delay, time step, judge
and 78-column output. After the rollout returns, `support_scan.py` reads
the recorded forces for all six contacts and the controller phases for
all seven crossings. The three-process worker writes a second JSONL
file alongside the unchanged fields of the first one. No measurement
is sent to the controller.

## Reproduction

Use an unused directory, the [bench environment](README.md) and a
baseline log from the same machine and numerical libraries. A replay
using another machine can differ even with the same controller. The
raw logs are grouped by label and seed to ignore scheduling order.

```sh
D="$PWD/mk3/bench/stair_crest/travel"
BASELINE=/tmp/travel/results.out
python "$D/build_scan.py" /tmp/support
cd /tmp/support
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python support_worker.py >study.log 2>&1
python "$D/scan_report.py" "$BASELINE" results.out.gz support.out.gz >scan.json
```

For a different pilot, select the same revision when building the
baseline and its replay, for example `build_scan.py /tmp/scan31 --revision 31`.
The original and instrumented workers keep their respective digests
across pilot changes. Comparing against another revision's baseline
instead measures both the change of controller and any numerical drift.

The report accepts gzip or plain JSONL. It checks every baseline and
repeated score against the pinned cohort and judge. The additional
rows must match the repeated run one to one. The repeated log supplies
three independent checks on the durations measured on riser seven.
`changed_rows` lists all differences in original telemetry. Inspect it
before interpreting any additional measurements as properties of the
baseline. Use `--partial` only with incomplete logs.

## Meaning of the measurements

For the main wheels, front rollers and rear rollers separately, the
vertical reaction is the signed net upward force in world coordinates
summed over the two members. A zero or negative value is an absence of
upward reaction for that group. A short interval without any positive
group means no upward support from those six elements at the sampled
poses. A small or negative summed force can coexist with a positive
group. These tests alone cannot establish equilibrium, failure, a
vertical gap to the geometry or continuity between samples.

Each interval is half open. Its two indices are simulator ticks of 2 ms.

- `off` lists every interval with no positive group from initialization
  through arrival or refusal. Fields are start, end, riser at start,
  mode, retreat flags in slots 12 and 32, number of ascending samples
  and number under dual commands. Approach, rebound and retreat appear
  separately from ascending samples in the report.
- `steps` uses active mode 1 with both retreat flags clear. Dual commands
  also require both arm states to equal 2. `cross` and `dual` count ticks.
  The three duration fields give the longest uninterrupted absence of
  all groups, front under dual commands, and front together with main
  wheels during ascent. `min_sum` is the minimum signed sum in newtons.
- Each `unloads` row records one unbroken absence of front reaction under
  dual commands. Start and end are followed by minima and means for
  main wheels, rear rollers and total force, then numbers of ticks
  without wheels, rear and all groups respectively.
- `traces` retains each such interval lasting at least 18 ms on the
  last riser, plus up to four samples on each side. This threshold only
  selects detailed traces. Shorter events remain in the interval list.
  Columns are tick, main, front, rear and total reactions in newtons,
  axle elevation above the top tread, pivot and link contributions,
  lower roller surface offset, estimated clearance, pitch, front angle,
  front angular speed, applied front torque, horizontal axle position
  relative to the nosing, and dual command flag. Units are SI.
  A trace with no return to positive front force in its extra samples
  gives a lower bound on the actual duration. Censoring is explicit.

## A long interruption on history/33052

A local rerun of this unladen historical draw reproduced every original
score in the Haswell log. The seventh crossing has several separate
interruptions. Its longest under dual commands occupies sixteen ticks
from 30.718 to 30.750 s. Rear withdrawal is requested at 30.750 s,
but the front reaction first becomes positive at 30.754 s, at 168.35 N.
That makes 36 ms of continuous measured front unloading, 32 ms of
which coincide with dual commands. The actuator delay is 6 ms.

During the 32 ms interval the wheels carry 35.78–119.22 N vertically
and the rear pair carries 93.29–140.31 N. The lowest simultaneous
sum is 156.01 N and the mean is 174.44 N. Their respective impulses
are 1.883 and 3.699 N·s. The weight impulse at 35.6875 kg is
11.203 N·s. The net vertical impulse from these forces and gravity
is −5.621 N·s. There is contact throughout this transient but the
reactions do not balance the weight.

The clearance calculation uses the previous integrated axle position
and the present angles, all referring to the same pose. For each of
the two ellipsoidal front rollers, use the lower support plane of the
40 × 12 × 40 mm radii and compare to the height of the landing.
From the last loaded sample at 30.716 s to maximum gap at 30.728 s,
the axle rises 3.651 mm. Pitch adds 2.978 mm, arm deployment offsets
5.780 mm and roll adds 0.001 mm. The computed separation changes
from −0.172 to +0.679 mm. The split between pitch and link motion
averages both evaluation orders of those two angles. This describes
the change of geometry. It does not isolate a causal controller term.

The separate campus recording 33001 uses another model, mass,
trajectory and surface. The 36 ms event on history/33052 does not
describe the last riser in that film.

## Complete replay of revision 30

The [two original campaigns](CAMPAIGN.md) were each repeated with the
additional offline measurements. The B host used the Haswell kernel
and C used SkylakeX. On each host all original telemetry fields were
identical for each of the 1,861 draws, including the 248 refusals.
Rows were paired by panel and seed. All durations are discrete counts
of 2 ms samples. The following observations cover 1,613 starts per host.

| Riser | No positive group, intervals B | C | Longest front interruption under dual commands, ms B | C |
|---|---:|---:|---:|---:|
| 1 | 0 | 0 | 56 | 56 |
| 2 | 95 | 95 | 68 | 68 |
| 3 | 79 | 73 | 46 | 48 |
| 4 | 80 | 84 | 58 | 58 |
| 5 | 111 | 103 | 34 | 34 |
| 6 | 149 | 136 | 32 | 32 |
| 7 | 0 | 0 | 32 | 32 |

The 514 intervals on B affected 390 starts. The 491 on C affected
383 starts. Of those draws, 315 had at least one such interval on both
hosts. All occurred outside dual commands, on intermediate crossings.
Initial settling separately accounts for 1,613 intervals starting at
zero and 1,613 more starting before 300 ms on each host. There were
no other intervals without an upward group during these departures.

| Duration, ms | B | C |
|---|---:|---:|
| 2 | 268 | 265 |
| 4 | 194 | 171 |
| 6 | 46 | 49 |
| 8 | 6 | 6 |

All six longest B cases reproduced on an AMD EPYC 9V74 with Haswell
OpenBLAS and an empty compilation cache. All original results and
support fields agreed. In all four ticks of each interval all eighteen
components of the six measured force vectors were zero. Rear release
had been requested 8–10 ms earlier. During the four integration steps
the axle travelled 4.85–5.34 mm forward and rose by 1.32–1.78 mm.
At the next sample only the main wheels produced reactions, carrying
82.08–172.36 N vertically. The axle movement does not determine the
motion of the centre of mass or the individual geometric clearances.

A separate run with an existing compilation cache showed differences
on every one of these six draws. The complete lists of intervals
without any upward group still agreed. Both sets of observations and
the names of all differing fields are included. These runs cannot
establish which aspect of compilation or execution caused the changes.

On the final riser, 14 departures on each host had a front interruption
lasting at least 18 ms under dual commands, with 12 in common. Over
the longest such interval per departure, the total vertical impulse
including gravity ranged from −5.621 to −2.377 N·s. The longer front
absence on history/33801 extends beyond the trace. Its observed 28 ms
is a lower bound. Guided/33001 is among the affected development draws
on both hosts. Its mass, course and errors differ from those of the
campus capture with the same seed.

### Evidence identifiers

The replay archive includes the raw baseline and repeated rows, full
support interval logs, local vector traces, separate sensitivity panel,
the scripts used to compare them and reproducible commands. The log
digests below are calculated on the decompressed bytes in receive order.

| File | SHA-256 |
|---|---|
| GYRA-crest30-appuis.zip | `20e906f5960a3ea8dd3dc2c1382922018ee1b6906b18c56978540713c834f06d` |
| B/support.out | `dbc64e8cdba3ef40a4b1ab0c61b862bd760369665534860e57ec2c1b5d482ed4` |
| C/support.out | `cfb719c50c6494dbc7e14159481d8766c2f8013227f74986a464c17e379e2ab8` |
