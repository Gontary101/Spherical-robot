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
