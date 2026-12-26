# Arm impacts under measured drive histories

The [seven-riser baseline](CAMPAIGN.md) and its follow-ups use a
2 ms physics and control step. The [arm load basis](../../../handoff/load_basis.md)
applies a 100 Hz filter to force along each arm at the pivot. The
calibrated limits are 600 N at the front and 570 N at the rear.
The previous LC8 calibration used other impacts. It leaves three
known overloaded cases and untested hardware assumptions. These
[hardware checks](HARDWARE.md) still apply.

## Three development examples with revision 35

The first two cases came from a fixed diagnostic set of 21 draws
selected from the first 1,046 jobs of revision 33 on B. The last
one came from a later review of the largest loads. The selection
cannot measure event rates. The rows below cover the complete
native contact episodes enclosing each filtered maximum.

| Draw | Arm | Time, s | Raw axial, N | Filtered axial, N | Contact, ms | Half height, ms | Axial impulse, N s |
|---|---|---:|---:|---:|---:|---:|---:|
| guided/33206 | Front | 8.422 | 778.78 | 432.20 | 26 | 2 | 5.077 |
| history/33677 | Rear | 11.032 | 979.24 | 541.04 | 58 | 4 | 6.414 |
| history/33272 | Front | 14.378 | 1,017.76 | 565.73 | 16 | 2 | 3.321 |

A contact lasts while either roller in a pair has nonzero net force
at the sampled instants. Half height uses the connected interval
around the maximum sum of contact magnitudes, down to half that sum.
Axial impulse is the signed time integral of the unfiltered pivot
force along the arm. It cannot determine the momentum of the robot.

- On guided/33206 the rising front roller encountered a nearly
  horizontal reaction, −874.16 N in x and +3.95 N in z. Its net
  contact impulse was (−5.482, −0.212, +0.708) N s in world axes.
- On history/33677 the rear rollers hit the approach floor, with a
  total vertical reaction of 1,076.18 N. Their world impulse was
  (+0.087, +0.002, +7.319) N s. The peak in revision 33 was 473.46 N
  filtered at the pivot. The first different command in 35 was the
  front request at 8.526 s, applied 4 ms later. This impact occurred
  32 ms later than in 33. Contact phase matters to the peak.
- On history/33272 the front rollers shared the impact. This case has
  the highest filtered front load in the three examples. It has a
  smaller impulse than the other two.

## Local time resolution

An isolated copy records 40 states from 30 ms before each filtered
peak. Reapplying every drive torque, starting at the beginning of the
flight, reproduces the six contact vectors and four hinge positions
exactly up to the end of each window. Restoring snapshot inertia,
orientation, warm start, clutch state and torque alignment reproduces
positions, velocities, the six contact vectors and the six-component
root wrench exactly over the 80 ms window at the original step.

Subsequent tests hold the original applied torques for each 2 ms
control interval. They compare the simulator's rigid-arm contact law
to the [LC8 flexible-arm model](../../../cad/calc_land.py) at 35 MPa.
No new control decisions are taken. This is a local integration check.
It cannot establish convergence of a closed-loop ascent.

| Draw | Model | Finest step, µs | Raw axial, N | Filtered axial, N | Raw peak change on last halving |
|---|---|---:|---:|---:|---:|
| guided/33206 | Rigid | 3.90625 | 611.24 | 366.89 | 0.046% |
| guided/33206 | Flexible | 6.25 | 651.25 | 586.34 | <0.001% |
| history/33677 | Rigid | 3.90625 | 790.85 | 485.89 | 0.124% |
| history/33677 | Flexible | 6.25 | 791.03 | 698.43 | 0.002% |
| history/33272 | Rigid | 3.90625 | 1,159.72 | 582.65 | 1.080% |
| history/33272 | Flexible | 6.25 | 1,147.91 | 952.07 | 0.269% |

The filtered comparison uses the bench recurrence, with coefficient
2π × 100 × h / (1 + 2π × 100 × h) for physics step h in seconds.
The archived reports also retain the separate exponential filter
used by LC8. Both the contact force and the filter depend on step
size. The last refinement error above uses the finer value as
denominator. Some changes are nonmonotone.

The 2 ms rigid peak can err in either direction. The flexible
replays can exceed the numerical 600 and 570 N marks at 100 Hz,
including two cases in the table. These marks were calibrated for
the 2 ms rigid simulation. The mechanical checks below use the raw
forces and moments of the individual replays, with no change to
the original campaign verdicts.

## Bearing and structural checks

Across 123 local replays of B and 31 additional replays of C, the original
[`calc_arm.landed`](../../../cad/calc_arm.py) checks run at every
sample. No calculated row falls below its required factor in this
sample. The 61902 trunnion is closest to its static rating with
the rear outer roller over a 1.8 mm gap on history/33677. At
35 MPa the trunnion takes about 1,978 N. A 20% stiffer contact
raises this to 2,107.92 N, only a factor of 1.063 below its
assumed 2,240 N capacity. The remaining roller takes the load
alone. A smaller peak axial force can accompany a greater demand
on this bearing.

| Bearing | Greatest equivalent load in the arm checks, N | C₀, N | C, N | C₀ / load |
|---|---:|---:|---:|---:|
| 61902 trunnion | 2,107.92 | 2,240 | 4,360 | 1.063 |
| CSK15 front | 2,177.31 | 3,420 | 7,400 | 1.571 |
| 6202 rear | 1,715.44 | 3,750 | 7,800 | 2.186 |

C₀ is a static load rating. The dynamic rating C does not specify
admissible impact load or service life. The rear 6202 ratings in
the project part list are recalled values awaiting confirmation.
Confirm the actual CSK15-2RS variant and the bearing installed in
the actuator. Transient loads at roller ends, permanent set,
fatigue, lubrication, housing modes and thermal effects still need
physical measurements.

## Shared reactions and plate

The complementary calculation applies each instantaneous wrench to
the isolated left plate in all 50 reference orientations and all four
support conditions of [calc_plate.py](../../../cad/calc_plate.py).
There are 116,208,000 combinations per mesh. The contact law for
angular or radial play admits zero moment or force while a gap
remains open. Maximum recomputed compatibility residuals were below
1.1 × 10⁻¹⁰ mm. Checks without play agree with the reference solver
to within 10⁻⁷ on 312 historical comparison states.

| Mesh size | 7 mm | 6.2 mm |
|---|---:|---:|
| Elements | 146,193 | 174,847 |
| Assessed nodes | 220,211 | 256,246 |
| 61810 equivalent static load, N | 3,065.872 | 3,065.825 |
| 61902 shared reaction, N | 1,252.138 | 1,252.138 |
| Output tilt moment, N m | 63.721 | 63.717 |
| Upper bound on von Mises stress, MPa | 99.080 | 96.503 |
| Lower bound on factor to 430 MPa yield | 4.340 | 4.456 |

The assumed static rating of a sealed 61810 is 4,150 N. The proposed
actuator test applies 80 N m. Neither value has been confirmed on
a physical specimen. The maximum differences between per-replay
extrema were 0.075 N for the output bearing, 0.546 N for the trunnion
and 0.0054 N m for the tilt moment. Keep the higher analytical
trunnion demand above. That case requires the couple of support
forces to carry the entire tilt moment.

The stress estimate combines the plate's six static unit fields.
For each pair of radial forces or tilting moments, the largest
singular value in the von Mises seminorm bounds stress at a node.
The axial force and axial torque use their unit fields directly.
Summing the four upper bounds after maximising over all retained
nodes gives a conservative result for one replay and one support
model. Taking the maximum over these combinations gives the table.
The calculation excludes the project's masked plate nodes, including
the regions near screws and rings. Dynamic amplification in the
supports and frame, full assembly motion and local stress
concentrations remain unresolved.

## Verification

The separate archive `GYRA-crest35-chocs.zip` has SHA-256
`d84d3ae2a1eed7084264133abd635c0d921e75b5c47747b66434e8f59e3eef14`.
It includes the original simulation packets, recorded drive histories,
local replay outputs, bearing and plate calculations, and methods for
rebuilding the plate influence fields. Run the following in a fresh
extraction. The last two commands need the reference CAD sources under
the directory in GYRA and the project's simulation dependencies.

```sh
sha256sum --quiet -c SHA256SUMS
python -B verify.py
export TREAD=best OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python -B verify.py --replay
python -B verify.py --all
```

The basic check regenerates the 21 contact reports and 154 replay
summaries. The short replay verifies 14 unmodified 2 ms histories
against the stored dynamical states. The full command repeats all 154
simulations and both seat sweeps. The archive's separate `reproduce.sh`
starts flights from the initial conditions. Its source comparisons
use the [campaign archives](FOLLOWUP.md) of 33 and 35. A solver or
numerical library change can affect agreement. Report the scope of
any discrepancy, including apparently small differences.
