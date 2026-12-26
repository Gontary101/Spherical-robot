# When the front roller cannot reach the landing

The [normal approach guard](DESCENT.md) of revision 33 passed the
180 selected sensitivity trials in both numerical environments.
It also produced two recorded failures on the seven-riser cohort,
`pair/37396` and `pair/37102`. Both occurred without cargo. The
first involved a rollback and excessive loads. The second exhausted
two retries on the sixth tread without starting the final crossing.
The targeted experiments here use the same seven-riser geometry, hidden
delay, noisy observations and release checks. No safety threshold or
condition for a counted arrival is changed.

## The rollback of pair/37396

A clean local replay of revision 33 with Haswell OpenBLAS reproduced
every B score, including nine violations. The main wheels already
carried 110.57 N at the request to lift the rear arm, at 29.426 s.
Their vertical reaction remained positive until retreat began. After
10 ms the front entered its search state. It never confirmed retraction
during this crossing. The [energy reserve](RESERVE.md) required that
confirmation, so it was unavailable even as the nose rose and the arm
could no longer reach. At 30.120 s the robot started to retreat.
It slipped over the preceding edge, reached the rear stop after the
rollback, and finished with only five completed risers. The peak rear
excursion was 18.732 mrad at 32.574 s. Stop code 10 is a failed
mission. The historical fall counter only counts codes 1, 2 and 4.

## Revision 34

Keep the original reserve for confirmed retraction. During an active
search after rear release, also permit it when the following test
passes. The measured pitch p includes the existing notch calibration,
and l is measured roll. At the start of dual support retain the
measured front roller centre height z0 in the existing slot 79. During
the final ascent estimate the lowest centre in the sagittal plane as

    z_min = measured_axle_z + 0.185 sin(p) − 0.4 cos(p)
    z_min − z0 > 0.035 + 0.046 |sin(l)|.

For positive pitch below 1.32 rad and arm angles from −90 to +90
degrees relative to the body, the minimum world vertical projection
of the link is attained at −90 degrees. The controller excludes the
folded region. The 35 mm allowance reuses the landing search band and
the roll term uses the larger lateral roller offset. This is a planar
estimate. Tilt, compliance, error in the original seating height and
surface irregularities can invalidate it. It is not a contact sensor.
All original limits on speed deficit, slip, pitch, torque, retraction
and the 0 to 0.25 rad crest interval remain active.

On `pair/37396`, the first change from 33 occurs in the request at
29.552 s and reaches the shafts 6 ms later. The recorded histories
agree up to that applied tick. The inferred minimum centre was
138.638 mm above the reference, with a 35.750 mm allowance. Tangential
speed was 0.46137 m/s against 0.51481 m/s requested. The reserve added
20.961 N·m in total at the wheels and subtracted 4.110 N·m at the
front, reaching the −12 N·m retraction limit. The calculation from
the measured state reproduced all four applied efforts exactly.

| Result on pair/37396 | 33 | 34 |
|---|---:|---:|
| Completed risers | 5 | 7 |
| Peak true pitch after release until retreat or crossing, rad | 1.272 | 1.315 |
| Rear upper-stop margin, mrad | −18.732 | 134.937 |
| Peak axial load at front root, N | 1,275.57 | 108.39 |
| Peak axial load at rear root, N | 880.02 | 280.92 |
| Excess compression, mm | 0.264179 | 0.050554 |

The higher peak pitch remains a cost. Arresting an already established
rollback lies outside the scope of this change.

## Revision 35

The first difference between 30 and 33 on the same draw occurred much
earlier, at 8.836 s during approach to riser two. The descent law
limited a −4.413 N·m front request to −12.468 N·m while the estimated
clearance was still 17.342 mm. Small changes to early arm motion can
alter later contact and retry decisions.

At nominal delay, retain the original landing servo until the front
tip's vertical speed v falls below −0.34 m/s and the remaining gap
is within the following estimate of the required braking distance.
The positive vertical Jacobian J is evaluated at the current pose.
Use the same 40 N·m braking allowance and 0.14 kg m² joint inertia as
the travel predictor. The horizon h includes one sample beyond the
selected delay. A 6 ms horizon requires two uncontradicted short-delay
votes. The default horizon is 8 ms.

    A = J × 40 / 0.14
    gap <= 0.006 − h v + (v² − 0.34²)/(2A).

The first term reserves one rise-error scale. The estimate assumes
constant velocity in transit, followed by constant braking. Coupling,
sensor noise, speed changes during transport and map error limit
its accuracy. The 18 mm approach window and the earlier limits on
joint state, pivot motion and leverage still apply. The inferred
late-response branch still uses the wider guard. No new state or
observation is added.

The distance test defers intervention on `pair/37396` until 8.850 s,
when the estimated gap is 10.076 mm and the calculated threshold
11.011 mm. The resulting arrival is at 35.898 s. The different first intervention
also changes the approach to the last riser. This trajectory cannot
isolate the effect of the reserve alone.

On `pair/37102`, revision 33 recorded retries at 30.990 and 38.490 s.
Each occurred 6.002 s into placement on the sixth tread. The first
change in 35 is the request at 9.284 s, at an estimated 17.951 mm gap
while preparing for riser two. The front torque changes from −8.425
to −5.104 N·m at 9.288 s. The first phase change differs at 11.746 s.
The arrival takes 33.852 s and covers all seven steps.

All eleven selected seven-riser
cases and ten selected perturbations reached the landing within the
thirteen limits on the Haswell kernel. These tests use inspected
inputs. They do not measure performance on an unseen cohort or
provide a hardware safety case.
