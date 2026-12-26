# Rear contact with the sixth riser on revision 35

**Decision for the film.** Keep revision 35 and the unloaded simulated
take 33001. Late rear contacts in the selected development trials
satisfy the local component checks and leave the tyres loaded.
Withdrawing the arm by a fixed extra amount introduced a
[landing failure](FOLD.md) on another trial. The observations below
give no reason to adopt this change for the film. The
[historical safety decision](../../../handoff/stairs.md) remains in
effect. Physical use on stairs is unqualified.

## Selection and timing

An [earlier search](FOLLOWUP.md#rear-recontacts) for positive vertical
reaction after release found five main-series cases. It can miss
a horizontal or downward reaction. Replaying all six components at
the rear found another case, guided/33615 on B. The targeted
repetitions include these main cases, its C counterpart and the
twenty published perturbations of guided/33662 on each kernel.
All 47 mission scores matched. The panel also matched every
78-column trajectory digest. No population rate follows from this
selection. The film uses a separate simulation.

The native check covers all nonzero rear forces beginning 60 ms
after release within the active final crossing. The first and last
loaded ticks define one window per affected trial, including any
intervening gap. In addition to the six windows below, nine B and
five C perturbations produced windows. The twenty windows represent
eighteen distinct trajectory digests. The control interval is 2 ms.

| Run | Start to exclusive end after release, ms | Peak on one roller, N | Rear impulse in x, N s | Least load on either tyre, N | Least forward momentum, N s |
|---|---:|---:|---:|---:|---:|
| B guided/33615 | 384–406 | 40.17 | −0.121 | 168.45 | 5.035 |
| B history/33642 | 350–426 | 148.70 | −1.143 | 141.32 | 3.605 |
| B pair/37190 | 406–444 | 57.03 | −0.254 | 116.58 | 4.064 |
| C fresh/35052 | 356–418 | 119.66 | −0.851 | 135.71 | 3.678 |
| C guided/33642 | 356–386 | 105.91 | −0.598 | 125.29 | 5.682 |
| C history/33642 | 350–426 | 148.70 | −1.143 | 141.32 | 3.605 |

For each window, replay from the start of the mission reproduced
all six contact vectors and four hinge positions exactly at every
sample up to the end of the capture. The state includes the warm
start, sampled inertia and applied torques. Starting there reproduces
positions, velocities, warm starts, contact forces and root wrenches
exactly. The native analysis sums each patch's force and moment about
the roller centre. This matters when a box and cylinder both react
at the same instant.

## Support and progress

In all twenty windows the front rollers were unloaded. The main
tyres alone provided at least 250.80 N vertically, with at least
116.58 N total normal load on each tyre. Across the longer interval
from 60 ms after release to the end of the active crossing, each
tyre provided at least 59.60 N vertically in these runs. Weight alone
would give a misleading measure of support during acceleration.

For each patch, hold its normal load, torsional moment and rolling
moments fixed in the solver's elliptic friction cone. Increase its
tangential reaction along the projection of world-forward onto the
patch plane to the cone boundary. Sum the added x forces, checking
the extra contact moment about each axle against the drive's actual
48 V torque-speed limit. In every frame the friction cone binds
first. At the cone boundary at least 57.15 N m of positive drive
torque remained available on each side.

This conditional capacity exceeded the simultaneous rear drag by
at least 106.41 N, or 77.76 N for equal added x forces on both
tyres. The calculation does not enforce moment equilibrium of the
base or predict the next normal loads. In 18 of 20 windows the
actual tyre impulse in x was negative. The robot relied on forward
momentum. Evaluating the full centre-of-mass Jacobian at each
pre-step pose and velocity gives a minimum of 1.243 N s in x.
The largest per-component residual between total momentum change and
integrated external force was 0.00351 N s over a window.

### Added impulses

At the first late contact, apply a separate square rearward force
through the centre of whichever rear roller records the largest
rearward force in the original window. The pulse lasts one sampled
actuator delay. Hold all four original applied torque histories
through the end of the original window plus one delay. All modelled
contact forces remain active. This prescribed external force can
continue after separation. It is a disturbance experiment, with no
feedback adaptation or claim that a real edge exerts that waveform.

For each window, test 0 through the initial forward momentum in
sixteenths, plus one and two times the measured rearward impulse.
Across 380 trials, the minimum vertical reaction of a single tyre
was 99.34 N and of the pair 238.01 N. In 19 trials the total forward
momentum changed sign even though the axle still advanced.
The smallest sampled extra impulse with such a reversal was
2.021 N s on C with the empty-body centre shifted 1 mm forward.
For all twenty trials adding twice the observed rear drag, the
minimum remaining momentum was 0.810 N s. These results sample a
finite grid and do not establish a guaranteed limit.

An independent impulse model holds each tyre's load-weighted normal
separation rate constant. With W the two normal rows, J the strongest
rear patch's normal row and A the full inertia matrix, solve

    (W A⁻¹ Wᵀ) λ = − W A⁻¹ Jᵀ
    m = 1 / [J A⁻¹ (Jᵀ + Wᵀ λ)].

This gives 1.697 to 2.374 kg effective mass. A rear normal impulse
of 1 N s changes each tyre's normal impulse by between −0.018 and
+0.183 N s in that linearisation. It holds orientation and load
sharing fixed, with free tangential motion. The first zero-normal
extrapolation is over 21 N s away for a 2 ms sample. Momentum can
reverse much earlier. This extrapolation must never be treated
as a working allowance.

## Local impact resolution and component loads

The [LC8 equations](../../../cad/calc_land.py) use compliant arms
and a quasi-static force law for the deformed tread, with velocity
correction. Reapply the measured drives from 30 ms before each
window to 40 ms after it. Use both rollers initially, at 35 MPa.
Across all twenty trials the largest change from 50 to 25 µs was
1.382 N on the hardest-hit roller and 3.569 N in axial force at
the pivot. The largest relative changes were 2.9% and 3.9%.
The largest roller force was on B guided/33662 with the initial
position 0.1 mm forward. Its native 2 ms peak of 165.54 N
underestimates the local flexible replay.

| Step, µs | Peak roller force, N | Axial at rear pivot, N | Same channel at 100 Hz, N |
|---:|---:|---:|---:|
| 50 | 264.09 | 339.38 | 237.97 |
| 25 | 265.00 | 340.88 | 240.14 |
| 12.5 | 265.52 | 341.50 | 241.24 |
| 6.25 | 265.77 | 341.81 | 241.81 |

These are local time-step comparisons under frozen applied torques.
The flexible model also changes the front clutch lock and removes
near-parallel duplicate contacts. Its lookup uses the edge table for
capsules only. The staircase has boxes and cylinders, both of which
select the flat table. The precise roller end, wear, a seized roller
and local cutting by a sharp edge remain outside the model.
The [earlier impact limitations](TRANSIENT.md) still apply.

For the same B perturbation with 42 MPa tread at 12.5 µs, a 1.8 mm
radial gap on the inner wheel left the outer roller carrying a
359.44 N peak. The contact lasted 6.85 ms and delivered −1.331 N s
in x. With both wheels available the sum of force magnitudes reached
459.52 N. The corresponding peak rear axial force was 355.04 N raw
and 250.58 N through the 100 Hz comparison filter.
These maxima arise in different experiments.

The supplementary archive `GYRA-crest35-contacts.zip` contains 105
local runs. Each window contributes one native reference, two
flexible replays with both wheels and two at 25 µs with alternate
radial gaps. The additional five runs above refine the most
loaded perturbation. No run ended with a loaded rear roller or
failed the component calculations applied to that window. The
largest integrated rear drag was 1.904 N s at 35 MPa with the
outer gap at 25 µs. The archive includes the event selection,
raw waveforms, replay programs and a French brief for the
manufacturer. Run `sha256sum --quiet -c SHA256SUMS` and
`python -B dynamics/snag/verify.py` from the extracted root.

### Interpretation for the assembly

The calculated LC8 trunnion and rear tip loads reached 877.68 N
and 744.67 N on the 42 MPa variants, against static capacities
of 2,240 N and an assumed 3,750 N. In the separate support model
for two plate meshes and four seat choices the largest equivalent
load on the assumed 61810 was 1,113.45 N against 4,150 N.
The largest bending moment was 21.78 N m. The assumed ratings
require confirmation. The native analysis also sweeps the pivot
orientation at 5° increments. The flexible replays use each
instantaneous hinge angle. Neither model includes a transient
as play closes.

The stock wheel rating of 50 lb is only about 222 N. Even the
35 MPa replay exceeds this value. The proposed assembly reuses
the plates and replaces the pins, sleeves and rollers. The stock
rating cannot qualify the plates for the new load path.
Apply the [hardware checks](HARDWARE.md) and ask the manufacturer
for the [unpublished ratings](../../../cad/README.md).
In particular, the planned 350 N lateral rolling test cannot
establish capacity against the 359.44 N impact on a riser face.
A captive test should reproduce the signed force history and
roller phase, including loads near an end. Report any binding,
loss of support, permanent set or rating exceedance. Retain the
separate [harder impacts and excluded cases](TRANSIENT.md).

## Passive warning experiment

A second run added only the surveyed edges, state estimates and
issued commands to the log. It reproduced every original trajectory
digest. The warning calculation sees the last twelve observations
and requests including the current sample. It uses no true edge
position, contact force or sampled motor delay. It begins checking
for a return after the roller first moves away. The logs retain
earlier flags separately.

In the sagittal plane, measure the estimated roller gap g to the
sixth face or the 9 mm rounded edge. Let n point from the surface
towards the roller, a be the rear arm's absolute angle as in
[RETRACTION](RETRACTION.md), and c be the closing speed. The
positive closing lever is J = 0.4(nₓ sin a + n_z cos a). For a
fixed pivot and the controller's assumed 0.14 kg m² joint inertia,
the effective mass estimate is 0.14/J². This approximation breaks
down near zero lever. No warning command is available there.

Estimate the wheel contact impulse over the preceding 12 ms from
the change of wheel angular momentum, bearing losses and issued
torques with each of four possible transport delays from 4 to
10 ms. Debit the largest observed braking impulse. Give no credit
for future drive. Subtract the speed needed to climb the remaining
estimated rise by inertia alone from the filtered tangential speed.
Multiply by the controller mass of 35.3 kg before subtracting the
braking debit. The nonnegative part of that budget divided by
twice the effective mass gives an incident speed allowance for
one ideal elastic impact. Repeated contact, motor action and base
motion can violate that estimate.

Project the gap and closing speed over each queued rear request
at frozen geometry. Test if the remaining gap covers one control
tick and the braking distance to the speed allowance under the
existing −60 N m withdrawal demand. Save a warning if any horizon
has excessive speed and insufficient distance. This observer
does not adjust any command.

With the pilot's mapped risers it gave **zero advance warnings**
in the twenty windows. At contact the mapped gap still read
+5.30 to +18.67 mm. In the hardest B case the estimated tread
between edges was 300.45 mm against an actual 319.40 mm.
A second estimate uses the nearest possible sixth face and
highest possible sixth tread relative to the estimated seventh
edge, retaining any closer or higher mapped value. The bench
offsets each edge by up to 5 mm independently, giving a maximum
330 mm tread and a minimum 118.6 mm rise. This envelope assumes
a correct seventh reference and applies only to this bench.

The envelope gave 18 advance warnings with 38 to 92 ms lead.
B guided/33615 and B pair/37190 had no warning. There are no
negative controls in this event-selected subset. False alarms
cannot be estimated. Keep the warning offline until independent
measurements support a bound on relative edge location and the
behaviour on ordinary clear passes has been evaluated. The
additional pitch, drive and joint limits would need an independent
closed-loop evaluation before using a warning to command braking.
