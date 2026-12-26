# Last-riser energy, contact and delay guards

This experimental revision addresses the [sensitivity failures](SENSITIVITY.md)
observed after the original crest30 campaigns. It uses the same 2 ms
tick, 114 state slots, observation packet, torque limits, surveyed
flight, motor delay model and judge. There is no seed, truth geometry,
true delay or simulated contact force in the controller. It does not
change the definition of a crossed edge, retreat, refusal or fall.

## Keeping energy for the crown

Near the end of the last ascent, the filtered tangential speed can
satisfy a gravity-only crossing test at the measured angle and still
be too low at the actual angle. Stopping pitch rotation with the wheels
then consumes the residual kinetic energy. The front roller may already
be out of reach.

Once retraction has latched and the rear arm is raised, a controller
term acts only for estimated angles a between 0 and 0.25 rad. It adds
a horizontal travel allowance of 13.5 mm. This combines 3% scale error
over 250 mm and an extra length of 6 mm, the nominal rise measurement
error scale. Adding these lengths is a design allowance. It is not a
statistical confidence interval or a bound on map error.

For observed filtered tangential speed u, radius of the axle path
R = 303.5 mm and rolling radius r = 294.5 mm, the target values are

    b = a + 0.0135/R
    v = sqrt(0.10² + 2gR(1 − cos b))
    T = Mr(g sin b + (v − u)/0.12).

M is the existing controller mass estimate. The speed reserve at the
crown is 0.10 m/s and the response horizon is 120 ms. The command
increment towards T is limited to 24 N·m total. It fades in over a
0.05 m/s speed deficit and falls to zero at 0.20 m/s wheel slip or
1.32 rad predicted nose-up pitch. The prediction adds 18 ms of positive
pitch rate and the stopping angle at 40 rad/s². When the retracted arm
has stopping room, reduce its demand by up to the added wheel torque
to retain the direct pitch moment. The lower bound for its new command
is −12 N·m. The remaining correction can still accelerate pitch. The
wheel increment is divided equally before independent clipping.

## Roller contact and joint travel

A nose dropping faster than an arm servo can follow can drive a front
roller into the tread. On an intermediate approach, if neither arm is
declared planted and the front pivot descends faster than the existing
0.34 m/s limit, estimate height against two nominal rises above the
lower flat. Within −30 to +35 mm of that plane and with a Jacobian
greater than or equal to 0.10 m, cap the request by a vertical velocity
servo for a 0.20 m/s descent. The cap itself is bounded below by
−40 N·m. Stronger braking requested elsewhere remains available.

Near the end of the final crossing, forecast the rear Jacobian after
12 ms of current angular motion. If it would drop below 0.10 m, the
wheel load-transfer term loses authority. Increase the release
clearance by 4 ms times the positive horizontal closing speed. This
extends the existing 8 ms transport allowance to 12 ms for this case.
The original calibration array remains unchanged.

For the free front arm after rear release, and for the rear arm during
retreat, add 14.4 mrad to the nominal 15 mrad impedance clearance. This
is the angular displacement from rest over 12 ms at 200 rad/s². The
cap uses 950 N·m/rad and 18 N·m·s/rad and can request up to 80 N·m
of braking. These accelerations are engineering assumptions. Angular
stopping distance still depends on initial rate, contact, supply and
pitch coupling.

## Late braking response

The [ordinary delay selector](README.md) compares inferred torque on
a freely retracting front arm to the request histories for 4 and 6 ms.
If both nominal histories predict retraction stronger than 20 N·m but
the inferred effort supplies less than half the weaker retraction, the
pilot retains four horizons (4, 6, 8 and 10 ms) until the last riser.
Slots 37 and 38 store the additional commands only in this state.
The separate downhill controller initializes its own memory before
use. This trigger is a conservative response to ambiguous torque.
It cannot identify an exact delay or compensate for missing commands.

The nominal benchmark still tests constant 4 and 6 ms delays. The
8 and 10 ms trials are extrapolations in a selected stress panel.
[Hardware checks](HARDWARE.md) remain outstanding.

## First local panel on revision 31

The local Haswell rerun used the entire 180-row plan described in
[SENSITIVITY.md](SENSITIVITY.md). The same cases served to diagnose
the previous controller and to develop this one. This is a regression
test. It provides no independent estimate of reliability.

All 180 runs finished the seventh step with no violation of the
thirteen limits or joint ranges. The nine identical delay repetitions
matched the corresponding control trajectory bit for bit. Nineteen
runs required at least one retry. Of the 180 trajectories, 14 were
bit-identical to their revision 30 counterparts. Retry counts changed
on 18 rows. Only the selected observations are covered.

| Condition | Runs | Minimum front margin, mrad | Minimum rear margin, mrad | Maximum excess compression, mm |
|---|---:|---:|---:|---:|
| Original inputs | 9 | 5.146 | 14.334 | 0.1013 |
| Alternate inertia | 9 | 4.766 | 15.052 | 0.0904 |
| Equal delay repeats | 9 | 5.146 | 14.334 | 0.1013 |
| One changed input | 135 | 3.091 | 14.171 | 0.1200 |
| Delay 8 ms | 9 | 9.329 | 13.023 | 0.0943 |
| Delay 10 ms | 9 | 2.564 | 6.671 | 0.1117 |

Maximum compression values are rounded up to 0.0001 mm. On the
unloaded pair/37307, the −1 mm and +1 mm starts finished in 33.408 and
36.102 s. The separate 4 ms delay trial finished in 34.292 s. Adding
0.02 to uniform friction gave 0.04772 mm maximum excess compression
and a 33.238 s arrival. These tests vary a single input at a time.

The first version of the energy correction alone resolved the three
blocked retreats in targeted probes. A subsequent contact and travel
guard resolved the front compression case, but left one rear pressure
violation and introduced one intermediate front joint incursion at
10 ms delay. The separate rear clearance and extended delay guards
addressed these before the complete local replay. A successful arrival
alone cannot reveal these failures.
