# Rear roller clearance after release

This development test follows the [five late recontacts](FOLLOWUP.md#rear-recontacts)
on revision 35. Seven previously examined draws were each run locally with
the initial body inertia represented as on hosts B and C. Fourteen
unmodified trials reproduced all 78-column trajectory digests, mission
scores and support summaries. These paired trials cannot estimate
population incidence. The campus film uses the original revision 35.

## Hypothesis

With pitch p and rear deployment q, the sagittal roller centre is near
x − 0.185 cos(p) − 0.4 cos(a), where a = 154.4° − q − p. For negative a
above −90°, a reduction of q lifts the roller and moves it away from the
riser face. The trial applies extra rear retraction torque after the
rear support command has ended, during normal final ascent only. It
uses the existing estimated pitch, rear encoder and release timer t.
The signed geometric gap and contact forces are recorded for analysis.

~~~
clip(x) = min(1, max(0, x))
g = clip((t − 0.060)/0.080) × clip((p − 0.95)/0.15)
    × clip((−a − 0.10)/0.20) × clip((q − 1.85)/0.15)
τ* = max(−120, τ − 120 δ g)
~~~

The offset δ is expressed in radians at a nominal stiffness of 120 N m/rad.
The added demand is bounded by 120 δ. The motor limits, communication
delay and judge are unchanged. The final two settings were added after
observing recontact at 24 mrad.

## Measurements

All 84 flights finished within the existing limits. The initial rear
support ended 6–10 ms after release in every trial. At 96 mrad the
first nonzero correction occurred 146–186 ms after release, and the
first change to a recorded trajectory occurred at 152–192 ms.

| Equivalent offset, mrad | Flights with recontact | Minimum gap at riser 6, mm | Peak on one rear roller, N | Largest increase in tread peak, N |
|---:|---:|---:|---:|---:|
| 0 | 5 | −0.366 | 148.70 | 0 |
| 6 | 5 | −0.347 | 150.84 | 28.44 |
| 12 | 5 | −0.376 | 165.11 | 11.96 |
| 24 | 5 | −0.409 | 129.42 | 0 |
| 48 | 4 | −0.470 | 176.46 | 70.04 |
| 96 | 0 | 1.037 | 0 | 93.39 |

The contact and distance window starts 60 ms after release and ends
with active final ascent. Any nonzero force component on a rear roller
counts. The gap uses both boxes and the rounded nosing of the sixth step.
The maximum difference between reconstructed overlap on all steps
and the simulator's penetration sensors is below 3 × 10⁻¹² mm.

At 96 mrad the five cases initially showing late contact have gaps
of 1.037 mm on both history/33642 representations, 5.193 mm on
pair/37190 B, 36.536 mm on guided/33642 C and 8.579 mm on
fresh/35052 C. Both history/33484 representations show rear contact
again after active ascent, starting at +2.176 s compared with
+2.174 s initially. The peak rises from 62.57 to 67.30 N.

## Load transfer and stability

The largest increase in the full-flight tread metric at 96 mrad is
on guided/33484, from 338.65 to 432.03 N on each representation.
The maximum in the sample remains 545.52 N. For each trial we also
compare all peaks from +60 ms through the end of the mission and
compare synchronous signals through the earlier of the two endings.
Time shifts can make synchronous differences much larger than changes
in the peak itself.

| Quantity | Greatest rise in peak, N | Greatest synchronous difference, N |
|---|---:|---:|
| Single tyre, including nosing | 43.63 | 290.53 |
| Single front roller | 25.19 | 118.50 |
| Single rear roller | 4.73 | 148.70 |
| Front raw axial load | 36.36 | 108.17 |
| Rear raw axial load | 0.89 | 110.30 |

The synchronous differences in axial loads filtered at 100 Hz reach
60.35 and 61.27 N respectively. The direct torque correction is at
most 11.52 N m, but through feedback the applied rear motor torque
differs by up to 65.56 N m and rear angle by 248 mrad. These observed
differences do not establish an upper bound outside the tested trials.

The simulated axle separation after release remains at least
689.51 mm against an 84 mm guard. From +60 ms it is at least 783.39 mm,
even though on fresh/35052 C the two axles move 57.85 mm closer than
in the simultaneous reference pose. The clearance from the 90° body
fold guard is at least 323.92 mrad. Whole-flight upper-stop margins
remain at least 7.57 and 15.03 mrad, front and rear. After release,
the front upper-stop margin can decrease by 0.894 mrad, remaining
at least 16.27 mrad. The rear lower-stop margin loses up to 36.33 mrad
and remains above 1.447 rad.

The local up axis retains a vertical component of at least 0.267 and
the peak pitch reaches 1.3005 rad. Applying the controller's assumed
18 ms latency and 40 rad/s² deceleration to the simulated pose and
positive pitch rate gives a projected reserve against 1.32 rad of
7.64 mrad at worst, down from 9.67 mrad. The largest individual drop
is 11.73 mrad on guided/33642 C. The projection neither certifies
available braking nor establishes static overturning stability.

The small gap, reduced braking reserve and increased loads warrant
a complete paired check of the development draws before considering a
revision. Compliance and snagging on physical rollers remain untested.

## Audit

Extract GYRA-crest35-repli.zip, SHA-256
`9ca2b31e975a0957ca867d4826368113967f65dd989871de167402bdfdf2545a`.
The analysis requires NumPy 2.5.3. The included French methods file
and readme document the optional full simulation repeat, including
the prototype that stopped after 12 trials during a failed inertia
initialisation check. Those 12 trials match the final series.

~~~sh
sha256sum --quiet -c SHA256SUMS
python -B verify.py
~~~
