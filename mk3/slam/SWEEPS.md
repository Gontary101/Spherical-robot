# One acquisition for registration and local navigation

The **optional** shared path in `together.py` couples a simulated scanner to
the odometry filter, pose graph and planner. Existing film takes retain the
sensor and motion models under which they were recorded. This experiment
does not modify the film. Use Python with the dependencies in the
[SLAM notes](README.md) and [the autonomy study](../autonomy/).

## Measurement model

At 10 Hz one sweep has 20,000 emitted rays. The navigation budget of
6,000 is a deterministic subset of emitted indices, independent of which
rays return. The two paths share all of the ranges, noise, blind sectors,
dropouts and illumination times on that subset. Navigation uses a 25 m
limit. Registration applies its own range and density selection. The
simulator alone rotates actual emitted directions by the prescribed mounting.
Its reported angles remain nominal. A change during a sweep affects only rays
at or after the change. The simulator samples physics at 500 Hz, IMU at
200 Hz and wheels at 100 Hz. Each interpolated body quaternion is normalized.
The same approximate scene is used for each 5 ms ray group. Within the group
the beam angles and the first-order range adjustment include the scanner
motion. Moving objects, glass, multipath, range mixtures and real scanner
timing need separate characterization. This path refuses simulated mirrors
and spurious returns. It discards the sweep if the mast was out of its raised
position by over 3 mm.

Let $a$ be the IMU position in body coordinates, $c$ the LiDAR centre,
$x_i$ a reported point and $C$ the recovered mounting matrix. If $(R_i,p_i)$
is the propagated IMU pose and $e$ denotes sweep end, navigation receives

$$
x_{i,e}=a + R_e^T [R_i (C(x_i-c) + c-a) + p_i-p_e].
$$

The mounting rotation must occur about the optical centre at ray time. A
rotation after motion compensation can displace an old echo even on a static
wall. A test with a rotating and translating sensor finds over 1 cm error from
reversing these operations, with the direct expression accurate to 2 pm in
the noiseless analytic example. The delivered body origin is $p_e-R_e a$.
Registration uses the pre-update mounting estimate, while planner projection
uses the updated estimate once released. Its trajectory remains the
pre-correction propagation used by registration. The packet flag
`mount_applied` prevents double rotation. The controller still has its original
low-level sensing model. The first map pose uses the scenario's known starting
position and heading.

## Two different questions

The filter may have centimetre position error while its mounting estimate
is wrong. To isolate mounting error, `paired_sweeps.py` looks **after** packet
construction. It de-skews each range three times using the same inertial
trajectory and noise, changing only the mounting. Projecting each difference
onto the estimated vertical isolates the contribution from this extrinsic
rotation. Only navigation echoes after calibration release are included.
Neither the true pose nor the reference scan goes into the estimator through
this check. Absolute ground height, alignment of a completed map and success
on an unknown route require separate checks.

On the first 18 s of `daily_round`, seed 6, the fixed rotation vector was
(+0.45, −0.30, 0) degrees. Of 2,474,996 returns over 179 sweeps, the planner
subset contained 741,615. The mounting gate opened at 12.3 s. Through 17.9 s
the 57 calibrated scans contained 236,064 planner echoes. The paired run
reproduced the motion and scan logs exactly. Errors below use absolute
vertical differences in millimetres. A second run with its own closed loop
and `--raw-navigation` drove 4.7 m versus 4.8 m. Its poses subsequently
diverge, so it cannot substitute for the paired comparison.

| Condition | Returns | P95 raw | P95 corrected | Above 15 mm, raw | Above 15 mm, corrected |
| --- | ---: | ---: | ---: | ---: | ---: |
| Fixed tilt, up to 3 m | 161,466 | 21.77 | 1.16 | 40,765 | 0 |
| Fixed tilt, further than 3 m | 74,598 | 67.78 | 3.52 | 58,479 | 0 |
| Zero mounting error, up to 3 m | 160,374 | 0.00 | 0.43 | 0 | 0 |
| After a +1° pitch change at 13 s, passive monitor, up to 3 m | 138,510 | 35.31 | 40.52 | 64,652 | 81,190 |

Echoes share a trajectory and are correlated. There is one drive per row
condition. In the last row the final position error rounds to 0.01 m even
though the post-change pitch error approaches one degree. Continuing to
apply that estimate worsens the height estimate. Hence the separate question
of **whether to keep using the measurement**.

## A latched conflict detector

The experiment reads the 6D innovation $z$, covariance $V=JPJ^T+S$ and two
tilt columns $A$ of the observation Jacobian before the odometry update.
Use $L L^T=V$, $L^{-1}A=U D W^T$ and $y=L^{-1}z$. The tilt that minimizes
the whitened residual is $d=W D^{-1} U^T y$. Its explained squared residual is
$T=\|U^T y\|^2$. The full residual is logged. It contains effects in
directions outside the tilt subspace. The threshold $-2\log(10^{-4})=18.42$
is a two-dimensional Gaussian reference **per eligible observation**.
Correlations, map approximations and covariance errors preclude a mission
false-alarm guarantee. There is no diagnosis of which sensor failed.

For a second, geometric check allocate 15 mm, half the 30 mm
`Caps.step_no` threshold, to this source of apparent height. At a chosen
distance $r=3$ m this corresponds to roughly 0.286° of tilt. Requiring
$r/\sigma_{min}\leq 0.015$ m screens out views too weak to resolve this
allowance even at one nominal standard deviation. For each tilt $d$, the
change in height of a horizontal unit ray is its dot product with

$$
h(d)=\frac{\sin\|d\|}{\|d\|}(-d_y,d_x).
$$

For two successive resolved scans let $p$ be the closest point of the
segment joining their $h$ vectors to the origin. Maximizing the smaller
of the two apparent height changes over horizontal unit rays gives
$r\|p\|$. The projection onto any unit ray is bounded by the projection
of this convex combination for the lesser of the two projections. The
ray $p/\|p\|$ attains the bound. If $p=0$, a normal to the segment gives
zero. Both tilt vectors use scanner-body axes. This compares possible
effects on the same body-relative direction, without implying an actual
echo exists there. It is not a measurement of a particular kerb.

Both tests require at least 30% registration overlap and the existing
`Mounting` release (heading span above 170° followed by more than 6 s, or over
60 s, or a retained calibration). With `--watch-mast --edge-watch 3` either
the one-sweep statistical threshold or persistent height of 15 mm raises
a latch. Two scans must be 100 ms apart for the second criterion. A missing
scan breaks the pair. The latch withholds LiDAR navigation and new map
keyframes and requests zero speed, zero turn and hold. It bypasses stale
reverse and steering requests, even before a local map exists. Odometry
continues to log. Recovery needs an independent inspection and a fresh run.
This does not prove a stop is safe in every low-level motion mode.

The development set uses seeds 0 through 6. The seven 18 s fixed-mount
controls generated no alarms. Seven applied roll, pitch or diagonal changes
of 0.5° to 1° after release tripped in 100 to 250 ms. Three used the
statistical condition and four the geometric condition. Both a −0.35° roll
change and a +1° yaw change went undetected. The decision is specialized to
tilt. Maximum sampled displacement after the alarm was 108.29 mm and maximum
sampled path length was 115.87 mm. These measurements start at the alarm,
exclude the detection delay and use 10 Hz position samples. The largest
observed speed on all short trials was 0.526 m/s rounded up. Automatic
navigation on uncertified ground retains the 0.5 m/s command cap described
in `control/lowlevel.py`. The 2 m/s rolling trial uses a separate surveyed,
closed course. No emergency stopping claim follows from these runs.

## Longer drives

Four follow-up runs use the same calibration offset and active two-part
monitor. Position error is the planar distance from the reported map position
to the centre in the simulator, at each 100 ms sample with a map pose. The
first 27 samples in each run lack that position. Distance driven comes from
the simulation log, rounded to the nearest 0.1 m.

| Recording | Scenario and seed | Duration (s) | Distance (m) | Goals | Peak position error (mm) |
| --- | --- | ---: | ---: | ---: | ---: |
| passage | daily_round 6 | 125.0 | 55.5 | 1/20 | 18.60 |
| market | no_stairs 1 | 81.4 | 27.3 | 2/2 | 27.67 |
| night | night_watch 2 | 125.0 | 56.0 | 1/5 | 86.08 |
| turn | daily_round 6 | 38.0 | 14.6 | 1/20 | 13.83 |

The market mission ended normally. The other three reached their requested
time limits. No run recorded a fall, touch or mast alarm. Two cautions follow.

* On the night run three place matches led to two graph corrections. The
  old summary records one because the flag from flushing the teaching
  queue is not returned through the keyframe path. Both map revisions
  were delivered, at 113.4 and 124.8 s. The last registration (54, 151)
  fits the coarse 0.5 m or 5° rule yet its horizontal mismatch relative
  to simulation is 170 mm. At the same last keyframe (124.6 s), the
  horizontal error is 6.72 mm for raw odometry in the start frame and
  83.63 mm for the final graph. The last navigation sample at 124.9 s
  reports an error of 86.08 mm. It belongs to a different instant.
* At 4.7 s in the turn test a +1° roll change occurs before calibration
  release. The detector is gated off during that manoeuvre. The estimator
  subsequently learns most of the new offset. At 37.9 s it reports
  (+1.330, −0.411, +0.047)° against an initial (+0.45, −0.30, 0)°.
  This is a missed change even with small position errors.

The monitor is a development instrument. None of these trials establishes
field reliability, a stopping distance or a safe operating speed.

## Which side of the wall did the scanner see?

A small registration residual alone cannot distinguish the two faces of
a partition. The original positional test still ranks candidates. The new
test can veto its winner. Rival scores and the lead required to declare
a unique match are unchanged.

For each local plane with unit PCA normal $n$ and centroid $z$, let $e_i$
be the nominal centre of the scanner in the local map at keyframe $i$.
The body frame origin is the axle midpoint. The deployed centre is 0.376 m
above it (256 mm plus 120 mm of travel), rotated with the body. Associate
each return to its nearest centroid within a voxel diagonal. Each scan casts
at most one vote at each centroid. The vote is the sign of
$n^T(e_i-z)$ if its magnitude exceeds two 150 mm voxels and zero otherwise.
If the absolute signed sum reaches three quarters of the number of scans
that contributed, use its sign to orient $n$. Otherwise leave the side
unknown. Flipping the PCA sign flips every signed vote and preserves the
physical direction. A change of viewing direction on the same side of a
wall also preserves the side.

A candidate still needs a neighbour within 120 mm. For an upright pair with
both orientations known, a scalar product below −0.5 after rotating the
source normal is evidence that the two surfaces face opposite ways. Count
that pair as a miss with the same denominator. The required fraction still
strictly exceeds 70%. All other acceptance tests also remain in force.
This development rule leaves several failure modes open, including
co-oriented repeats, reflections, mixed voxels and unobserved translation
or flexure at the optical centre.

### Matched runs at 35.580 kg

The 125 s night run above was repeated with the same mass, seed, controller
and scanner. All 172 keyframes and their 916,116 points agree with the
archive. The nominal eye-position test was also bounded with each eye
displaced independently by up to 3 mm in any direction, keeping points
and transforms fixed. All three opposed-pair counts stayed the same.
This sensitivity test does not model new emission directions.

| Keys | Close | Opposed | Remaining / eligible | Match error in simulation | Decision |
|---|---:|---:|---:|---:|---|
| 43 → 122 | 1,617 | 8 | 1,609 / 1,902 | 10.76 mm | accept |
| 43 → 137 | 1,703 | 6 | 1,697 / 1,966 | 14.08 mm | accept |
| 54 → 151 | 2,458 | 813 | 1,645 / 2,715 | 170.20 mm | reject |

The estimate still corrects by 7.016 mm at 113.4 s. The second update at
124.8 s disappears. At the final keyframe, horizontal error falls from
83.63 to 11.41 mm. Raw odometry there is better at 6.72 mm. The peak over
1,223 valid navigation observations falls from 86.08 to 18.52 mm. At
124.9 s the errors are 86.08 and 9.31 mm respectively. The first 1,249
rows of navigation agree byte for byte. Only one row follows the change
in commands. Both runs reach one goal out of five in the allotted 125 s.
The market control reaches two out of two in 81.4 s with identical values
in all ten logged arrays. There is no eligible loop closure in that control.

The development pair was selected after observing the night failure.
No operating success probability can be inferred from these numbers.
The geometry tests use synthetic planes, including a reverse traversal,
opposite and grazing views, unequal point counts and a tie at the strict
threshold. The estimator never reads object identities or reference poses
to choose a side.

## Prospective 240 s night pair with the 35.686 kg inertia table

The pair is recorded in `GYRA-Ronde-35686.zip`. Before running either
variant we fixed night_watch, seed 2, the 240 s limit, the original
two-part mast monitor and shared sweeps at (+0.45, −0.30, 0) degrees.
The route and seed were known from development on the earlier mass.
The new inertia table and 115 s extension were held out from tuning.
There was no parameter update between runs. This is one simulated pair.

Both runs use e8f338c with only the mass table and its label replaced in
`sim/model.py` from the independent b30959c CAD export. The seven CAD
bodies total 35.686142 kg. The compiled bodies total 35.6860 kg plus
0.001 kg for the empty payload placeholder. The runs differ only in the
orientation check in `loops.py` and `slam.py`. The two simulations reached
two of five goals in the allotted time, covering 105.4 and 110.3 m. Neither
logged a fall, touch or mast alarm. Each log has 2,373 valid map positions.

| Online horizontal error (mm) | Original | Oriented faces |
| --- | ---: | ---: |
| Median | 16.41 | 6.32 |
| 95th percentile | 49.63 | 11.62 |
| Peak | 71.64 | 39.41 |
| At 124.9 s | 69.67 | 6.58 |
| Median from 125.0 through 239.9 s | 29.20 | 6.68 |
| At 239.9 s | 43.43 | 2.87 |

The first rejected registration (45, 111) is 97.90 mm off horizontally.
Removing 51 opposing votes leaves 1,460 of 2,101 points, 69.49%, below
the unchanged strict 70% gate. The original combines it with (45, 122)
at 102.6 s. At 102.7 s both simulated centres still coincide while map
positions disagree. At 102.8 s the previous commands and physical states
first differ. The later (57, 149) original and (57, 151) oriented matches
come from different inputs. The oriented run rejects the latter, 169.59 mm
off. Its eleven retained registrations are 0.74 to 14.72 mm off.
The fraction of closed cells near a reference obstacle is lower in the
oriented run, 0.794 versus 0.812, over different paths.

Reprocessing each input sequence with *both* estimators isolates the graph
change. The final graph's horizontal RMS error drops from 33.97 to
5.44 mm on the 291 original keyframes and from 31.58 to 6.09 mm on the
308 oriented-run keyframes. This comparison uses each run's fixed
keyframes and does not issue commands.

The deployed optical centre is 0.376 m above the axle centre in body
coordinates (spec.LIDAR_Z0 + spec.MAST_TRAVEL, in millimetres). All 2,399
sweeps in each run passed the mast extension check. Perturbing the voting
eye by up to 3 mm in any direction leaves the thirteen opposition counts
unchanged with the oriented run's points, normals and associations fixed.
This does not test a displaced scanner generating different returns.

### Dock descent

On the 8° descent the sampled longitudinal speeds reach 1.179 and
1.160 m/s for active commands of 0.500 and 0.496 m/s. Both have eight
consecutive samples above 0.50 m/s around the peak. The map version
does not change during either rise. Independent horizontal chords from
the simulator positions reach 1.140 and 1.160 m/s over 100 ms. These
are observed speeds, not a validated operating limit. At 10 Hz the logs
cannot identify tyre slip, actual braking torque or tip contact timing.
A dedicated ramp test would need synchronized 500 Hz control and contact
logs. To recompute the path metrics from the extracted archive, run in
`mk3` with NumPy installed.

~~~bash
python slam/check_night_ramp.py /path/to/extracted/GYRA-Ronde-35686
(cd slam && python -m unittest -q test_night_ramp)
~~~

The archive also contains the pre-run protocol, input hashes, both logs,
graph replay, source snapshot and the offline analysis scripts.

## Reproduction

Run in `mk3`. Preserve the original pre-change reference log in the data
package. It was generated by the unmodified odometry, seed 6, 18 s, full
physics and filter, without shared acquisition. The seven legacy arrays
match byte for byte, and only wall and CPU timings vary in the scalar
results. Exact replay depends on the same input data, numeric libraries
and single-thread settings. No released driver or assembly edits are needed.

~~~bash
python slam/run_sweeps.py new_output --list --extended
python slam/run_sweeps.py new_output --original archive/original.npz
python slam/audit_sweeps.py archive --out replay.json
(cd slam && python -m unittest -q test_audit_sweeps test_timed_sweep test_orientation test_side_votes)
(cd autonomy && python -m unittest -q test_mount_gate test_follow_age)
~~~

The acquisition driver requires an unused target directory. Add `--extended`
to run and audit four longer trials. The offline audit needs only NumPy. It
recomputes decision logic, timing, echo counts and distances from the recorded
arrays, while paired distribution checks require the simulation rerun.
The runtime and offline tests use independent formulae for the distance to the segment. `rows` includes
the previous v,w command at indices 7,8. Therefore a command issued on tick
k first appears in row k+1. `scans` logs returns, subset, calibration flag
and estimated rotation vector in degrees. Its count includes projected
echoes even when withheld downstream. `innovations` stores pre-fit estimates
and `height` stores geometric eligibility, pairing and common height.
