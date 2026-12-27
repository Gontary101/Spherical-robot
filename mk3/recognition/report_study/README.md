# When may the lost-ball search report a position?

This development study adds a read-only decision at the end of one search
inspection. It leaves the historical robot, its obstacle list, motion
planning, thresholds, film and guide selection unchanged. No announcement
from this study authorizes a move. **Keep the experiment offline.** The
same input can be produced by a real ball and a convincing lookalike.

See RESULTS.md for the six recorded development prefixes and the
separate exploratory geometry result. VALIDATION.md describes the
proposed blind study, which has not been run.

The motivating failure is in `recognition/trial.py`, function `ball`. Once
the active place ceases to be `_ball`, the trial consults
`nav.seen.objects("ball")` within 1.5 m of the proposed position. A step
can end in failure. In `memory.py` a stored object's confidence is the
maximum across its observations, and its measured flag can come from an
older hit. In `seen.py` the sure flag can stay set across misses. A cached
entry therefore cannot certify a fresh sighting. The short regression
in `test_memory_retains_old_evidence` uses those two original modules.
A score of 0.81 persists after a second hit at 0.16 and two misses.

## Interface and assumptions

`ball_report.decide(window)` is pure Python. It returns an immutable
`Decision`. A refusal has a reason and no coordinates. A positive decision
contains a **candidate** position in map metres, the last actual capture
time, the supporting capture time, and the geometric angle bound. Consume
it once at the end of the inspection. Do not retain it as an observation,
send it to a tracker or change collision avoidance.

`capture.instrument` shows how to obtain the window in a simulation. The
input contract is as follows.

- `start`, `arrival`, `now` are seconds on one monotonic sensor clock.
  `arrival` is the transition to the arrived phase. `done` is the actual
  completion bit of this specific inspection. The look must complete,
  include a full second at the place and finish within 45 s of the request.
- `anchors` holds the odometry-frame XY positions of the entered ball
  candidates at the request. This conservative adapter requires exactly
  one. The candidate selects a search neighbourhood only.
- `source` and `final` are the initial and final registrations
  `[cos(yaw), sin(yaw), tx, ty]`, mapping odometry XY to map XY.
  `continuous` means that the odometry frame and registration stayed
  valid. The adapter checks navigation certainty and continuity of the
  local map object on every tick. A new implementation must propagate
  resets even if a map is rebuilt in place. The candidate must shift
  by at most 0.25 m between the two registrations.
- `pictures` contains **every** delivered raw picture in the last eight
  seconds, including empty pictures. Their `t` is the capture time, not
  the time of a prediction, a cached detection or packet delivery.
  `xy` and `yaw` are the robot's capture-time axle position in odometry
  metres and heading in radians. `side` is 1 for the front or −1 for the
  rear. Two simultaneous cameras count once. The historical simulator
  provides synchronized timestamps. Asynchronous cameras would need a
  separate observation clock.
- `finds` is a list of raw detections with `cls`, `at` (odometry XY),
  `conf`, `sd` (metres), and `fit`. Only `fit is True` counts as a
  measured surface consistent with class size and map. `None` is a
  picture-only range estimate. Simulation identity, labels and truth
  sizes never enter the decision. There is no detector authentication
  in this prototype. Predictions must never be resubmitted as pictures.

## Decision

1. Consider raw ball finds at score ≥0.15 within 0.35 m of the nominated
   position. Keep the two most recent picture times, even on a miss.
   Each needs a unique nearby ball, a score strictly above 0.30,
   a measured range, positive sd ≤0.15 m, and a centre within 2.5 m
   of the axle. Require a horizontal projection inside the colour
   camera's field at the measured heading. This is a planar check.
2. Both pictures must be at or after arrival and 0.15 to 0.25 s apart.
   The latest must be at most 0.40 s old and the preceding one at
   most 0.60 s old. These assumptions use the simulator's 5 Hz
   cadence and 0.15 s processing delay. The two positions must
   agree within 0.22 m.
3. Require a third, earlier measured observation with the same range,
   bearing and uncertainty checks, at score ≥0.15, after the request
   and at most six seconds old. It must agree within 0.22 m with both
   recent estimates. Use a minimum axle displacement of 0.25 m and the
   angular test below. A mere change of heading at rest fails.
4. Transform only the latest accepted position to the map. All refusals
   are explicit. The first failing condition supplies the reason. Several
   conditions can fail in the same inspection.

The score and range distinction follows the proposal in the original
recognition README. The clock windows, geometric tolerances, separation,
third observation and conservative ambiguity rules are hypotheses for
testing. They are not calibrated field limits. A low sd omits occlusion
bias. A repeated score gives no independence guarantee.

### Geometric test

For the latest estimate p, let the earlier and final lens positions be
a and b. The built lens is 0.2629 − 0.015 sin(20°) m ahead of the axle in
its camera direction, including for the modelled rear camera. If the true
centre is in the disk of radius r = 0.10 m about p, the largest bearing
change at a is the angle to a tangent to that disk. The triangle inequality
for angles gives the following lower bound on viewpoint separation.

    max(0, angle(a−p, b−p) − asin(r / |a−p|) − asin(r / |b−p|))

Use zero if either lens is in the disk. Require at least 5°. This is a
conditional geometric sensitivity test. It assumes correct lens poses
and does not imply a 0.10 m location guarantee. The disk test samples
13,320 boundary points across 37 configurations.

At the historical 1.1 m axle standoff, two positions aimed at the same
point on level ground need approximately 18.64° separation under the
first rule. The corresponding chord is 0.356 m. A longer straight approach
towards the centre can still give zero separation. These requirements confer
no permission to travel along that chord. A future planner would need
a reachable, visible, safe second viewpoint or an explicit refusal.

## Separate geometry diagnostic

After inspecting seed 4 we investigated whether two independent bearing
error bounds can be pessimistic for a **single** stationary uncertain
target. The answer is yes. See VIEW_GEOMETRY.md for the derivation and
`view_audit.py` for the diagnostic. That calculation preserves all other
conditions and remains separate from the frozen rule.

## Reproduce the study

Place this directory under `mk3/recognition` or run it independently.
Set M to the absolute path of the project’s mk3 directory. Use the
existing simulation environment including NumPy, SciPy, Numba and MuJoCo.
No images, network connections or network weights are needed.

```bash
export M=/path/to/project/mk3
export PYTHONPATH="$M/recognition"
export GYRA_MK3_SNAPSHOT="$M/autonomy/tools/c6"
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export NUMBA_CACHE_DIR="$(mktemp -d)"
unset KEEP TRACE GYRA_OLD_WALKERS
P=python3
"$P" -B -m unittest -v test_ball_report test_study test_view_audit
sha256sum --quiet -c policy.sha256
sha256sum --quiet -c diagnostic.sha256
```

The existing small development logs support replay without driving.
Use new report filenames. The geometry diagnostic is post hoc. The
evaluation script verifies a common source inventory across all six
prefixes and a matching empirical sensor table.

```bash
"$P" -B evaluate.py dev "$M/recognition/sensor.json" replay.json

"$P" -B view_audit.py dev angles-replay.json
```

To repeat the original prefixes from scratch, assemble a private source
tree with the 112 exact files listed in `sources.sha256`. Supply further
historical mk3 directories after "$M" if the current worktree has changed.
The archived versions of `autonomy/stack.py` and `autonomy/simworld.py`
used here were recovered from revision `cc3c841`. An unavailable digest
stops setup. Never substitute unverified inputs. Each historically
inspected drive runs once in a fresh process. Hardware and library
revisions can affect motion and duration.

```bash
set -e
MANIFEST="$PWD/sources.sha256"
S="$(mktemp -d)/mk3"
"$P" -B stage_sources.py "$MANIFEST" "$S" "$M"
export PYTHONPATH="$S/recognition"
export GYRA_MK3_SNAPSHOT="$S/autonomy/tools/c6"
(cd "$S" && sha256sum --quiet -c "$MANIFEST")
mkdir repeat
for s in 1 4 2 5 3 0
do
    "$P" -B capture.py "$s" "repeat/day$s.json"
done
(cd "$S" && sha256sum --quiet -c "$MANIFEST")
"$P" -B evaluate.py repeat "$S/recognition/sensor.json" repeat.json
```

The capture wrapper temporarily observes the historical `trial.run`
and `trial.spot` in its own process. It saves the actual target separately
for scoring and forwards calls without replacing their decisions. Its
per-tick history excludes the simulator's true identity and keeps misses.
Only ended inspection windows are retained. The wrapper does not issue
orders or bypass the original planner. The current trial itself uses the
simulated position when constructing a search waypoint. This study does
not fix that limitation.

The old policy decides on a later tick after leaving the look. The shadow
policy decides at the end itself. An alternative decision would change
the rest of the mission if deployed. The study therefore compares report
opportunities on recorded histories only. It cannot establish the travel
time, safety or coverage of a new closed loop. All source labels and
results are developmental. See PROTOCOL.md for the protected split.
