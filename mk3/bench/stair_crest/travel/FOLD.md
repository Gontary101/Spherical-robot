# Failure of the front fold guard after rear retraction

Revision 36 applies the [96 mrad-equivalent rear adjustment](RETRACTION.md)
throughout the development set. It failed a predeclared sensitivity
case. The failure occurred on the landing after the seventh step.
Revision 35 remains the reference for the camera take.

## Paired sensitivity results

The sensitivity panel uses 180 cases per host. For each host the
same draws and perturbations were used on both revisions.

| From 35 to 36 | B | C |
|---|---:|---:|
| Arrived within limits on 35 | 180 | 180 |
| Arrived within limits on 36 | 180 | 179 |
| Identical trajectories | 1 | 2 |
| Higher / lower tread load | 21 / 10 | 28 / 8 |
| Largest increase in tread load, N | 103.13 | 197.70 |
| Higher / lower roller penetration excess | 7 / 1 | 5 / 2 |
| Largest increase in excess, mm | 0.01127 | 0.01127 |
| Higher / lower source energy | 179 / 0 | 177 / 1 |
| Largest energy increase, J | 8.70 | 8.70 |
| Smaller front upper-stop margin | 9 | 6 |
| Largest loss of upper-stop margin, mrad | 0.936 | 0.925 |

Tread load and penetration excess were the only two of the thirteen
judge metrics that changed. The single decrease in source energy
on C comes from ending the simulation early. Retry counts were
unchanged. A six-component check of rear roller force on B found
nine late recontacts during active ascent in the reference panel.
Five had escaped the positive vertical reaction query. On revision 36
one remained on B and none occurred on C. The B event on guided/33662
with a +0.1 mm initial position change reached 139.61 N for 8 ms.
All 180 B histories matched for the first 60 ms after release,
including every earlier command and contact sample.

## A failed case on C

On guided/33662 with the mass centre shifted +1 mm along x, rear
support ended 8 ms after the release command at 26.800 s. The rear
roller had 6.02 mm of clearance from riser six in the late contact
window. The mode changed to landing at 27.564 s.

The front deployment q must stay above 154.4° − 90°. The simulated
head axes stayed at least 692.81 mm apart against an 84 mm guard.
The angular guard had only 0.148 mrad left in the final recorded
pose. The next integration crossed it by 1.112 mrad. The guard stops
the simulator before logging the offending pose, so the final joint
values were also read directly from the simulation state. The original
code 13 failure stands.

Once the front world angle a = 154.4° − q + pitch exceeds 90°, the
normal-load term in the landing servo changes sign through its lever
L cos(a). It then contributes to retraction. Damping of the arm in
world coordinates can allow relative retraction when the body pitches
forward. The retraction command at the rear changed the initial
conditions of this landing.

## Delay and available braking

Revision 37 tests an intervention during forward landing with the
front retracting and the lever reversed. Let I = 0.14 kg m² include
the rotor. For each hypothesised delay of two to five ticks, estimate
the residual torque η from I times the last change of arm speed over
the sample interval, minus the corresponding previous motor request.
Integrate pending requests with this residual held fixed. Reserve one
additional tick of closing motion. For remaining angle D, sample
interval h, and positive braking acceleration B = (25 + η) / I,
the velocity limit follows from
D + h w ≥ min(0, w)² / (2 B).

~~~
w_min = B h − sqrt((B h)² + 2 B D)
~~~

The guard raises the current request to satisfy the most restrictive
of the delay hypotheses, with a 25 N m ceiling on the corrective
command. The ceiling follows the existing front retraction servo.
If D or B is nonpositive the guard requests the available braking
torque. The disturbance can change abruptly, and previous requested
torques can differ from delivered torques. This method provides a
testable prediction and does not establish a safety guarantee.

The full simulated front inertia with the other joints locked was
0.140038 kg m². From 28.106 to 28.122 s on 36, the effective inertia
from the inverse mass matrix ranged from 0.12239 to 0.12255 kg m².
At 28.106 s the instantaneous contact constraint contribution to
relative front acceleration was −8.48 rad/s². Replaying all applied
torques in the second process reproduced all six force vectors and
four hinge angles of that process exactly. Then a counterfactual
braking experiment restored each state, retained the actual 6 ms queue,
applied +25 N m at the front and held the other three torques at
their last queued values.

| Decision on 36, s | Margin at frozen mass and reactions, mrad | Reintegrated margin, mrad |
|---:|---:|---:|
| 28.106 | 5.921 | 6.541 |
| 28.114 | 0.241 | 0.835 |
| 28.116 | −0.943 | −0.420 |
| 28.118 | −2.066 | −1.112 |

At 28.118 s the queue alone crosses the limit. The calculation
finishes at the first violating step. During the decision interval
the acceleration from the mass matrix and generalised forces agrees
with the solver within 5 × 10⁻¹⁴ rad/s² on both 36 and 37. An initial
attempt to require such agreement across the entire trajectory failed.
The worst residual across the five full excerpts is 0.14441 rad/s².
The archive includes this failed check, the measured residuals and
the separately integrated velocities.

## Targeted comparisons

The first compilation reproduced all eleven selected C trajectories
of 36 and the original critical trajectory of 35. A second process,
using an existing compilation cache, gave different numerical results.
The largest difference in hinge positions around the critical event
was below 1.7 × 10⁻¹³ rad. Across the full excerpts of the five settings
it reached 13.75 µrad. A single contact force component differed by
up to 2.031 N. The source of this variation is unresolved.

| Setting | Minimum front margin, mrad | Minimum rear margin, mrad | Late rear roller peak, N | Final pitch, rad |
|---|---:|---:|---:|---:|
| 35 | 641.927 | 388.376 | 54.46 | 0.051 |
| 36 | −1.112 | 371.656 | 0 | 0.184 at the last logged pose |
| 37 | 3.669 | 371.656 | 0 | 0.067 |
| 38 | 707.194 | 361.804 | 0 | 0.503 |
| 39 | 125.467 | 376.107 | 58.45 | 0.059 |

Revision 37 modified five requests, starting at 28.106 s.
Its largest direct addition was 24.13 N m. It reached the landing
56 ms later than 35, with rear support restored. All ten other
targeted histories remained identical to 36. No late face contact
occurred in these eleven experiments. The earlier projected pitch
reserve still reached −25.28 mrad. A landing-only intervention
cannot prevent an earlier recontact in the B panel.

The separate test 38 imposed gravity compensation plus damping
of relative retraction when the normal-load lever reversed.
The case ended with no restored rear contact. Test 39 combined
the braking guard with an attenuation of rear recall using the
existing pitch reserve. It restored two contacts of 58.45 and
75.01 N on the eleven C cases.

## Evidence

GYRA-crest36-garde.zip has SHA-256
`7148b84e33454cfcf35ec713d9a26306cf016a2448ad68bc94bab0403056fae1`.
Run the following on an empty extraction for the targeted trials.

~~~sh
sha256sum --quiet -c SHA256SUMS
python -B fold36/late/verify_late.py
~~~

An optional argument gives the path to GYRA-crest35-repli.zip for the
logical check of the fourteen earlier nominal retraction trials.
No recorded sample in that set could activate the landing guard,
even allowing the full 20 mrad pitch correction.
The archive documents how to repeat the simulations. These are
reused development cases with numerical and hardware limitations.
