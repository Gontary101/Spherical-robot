# Distinguishing a commanded landing from free retraction

Revision 31 addressed [local sensitivity failures](SENSITIVITY.md).
Its additional control of the front roller also modified intermediate
crossings during retraction. The wider seven-riser cohort revealed
three regressions, including a stop following a rollback on
guided/33601. This finding takes precedence over the earlier success
of the local 180-row panel.

## First difference from revision 30

A local Haswell replay on an AMD EPYC 9V74 reproduced every score
recorded in the B logs for all four draws below on both revisions.
The runs used separate empty compilation caches. The first changed
applied front torque occurred after the programmed motor delay.
The samples before that first difference have identical recorded
observations, controller phases, applied torques and forces. The
last two columns show the torque at that first changed tick.

| Draw | Request, s | Delay, ms | Riser | Front state | Estimated gap, mm | 30, N·m | 31, N·m |
|---|---:|---:|---:|---:|---:|---:|---:|
| guided/33601 | 16.272 | 4 | 3 | 0 | 34.845 | −4.732 | −8.390 |
| history/33492 | 9.480 | 6 | 2 | 1 | 34.622 | −4.053 | −10.652 |
| history/33484 | 8.452 | 6 | 2 | 0 | 34.370 | −4.432 | −10.886 |
| guided/33484 | 9.054 | 6 | 2 | 0 | 34.912 | −3.772 | −10.542 |

At first support on riser one, reconstruct the pitch calibration from
the measured rear joint angle and the flat-plane constraint in
`control_climb`. At each later pose subtract this calibration from
observed pitch. In the following equations p is corrected pitch,
w its rate, q the measured front angle and u its rate. All lengths
are in metres and rates in SI units.

    a = STOW − q + p
    J = 0.4 cos a
    gap = 0.2945 + 0.185 sin p + 0.4 sin a − 0.040 − 2 × 0.1286
    v = measured_vertical_velocity + 0.185 cos(p) w + J (w − u)
    cap = max(−40, −9.81 × 0.23 cos a + 12 (v + 0.20)/J).

The cap exactly reproduced the first differing front torque on each
draw. This calculation locates the first intervention. It does not
prove that any one later impact can be attributed solely to one tick.
The gap is estimated against a nominal two-rise plane. Neither actual
riser height nor true body pitch is used by this guard.

## Controller change

Keep the existing front velocity servo when the front is being lowered
(state 1) inside the 18 mm approach band of the original `land` and
`soft` functions. During ordinary retraction (state 0), leave the
original arm control in charge. A late response inferred from shaft
dynamics retains the wider −30 to +35 mm interval of revision 31,
including retraction. The previous conditions still apply. The pivot
must descend faster than 0.34 m/s and neither arm can be declared
planted. The Jacobian must be at least 0.10 m. Only the activation
condition changes from [revision 32](BRAKING.md). There is no new
measurement, case selector, controller state, or change of judge.

## Targeted local replay of revision 33

The four cases share all recorded samples with revision 30 until the
last ascent. The energy reserve or joint impedance first changes a
request at 33.662, 37.506, 28.366 and 27.472 s respectively in the order
of the table. The first two cases now finish in 38.838 and 42.468 s.
The front and rear upper-stop margins on guided/33601 are 4.416 and
159.663 mrad. On history/33492 the maximum excess compression falls
from 0.197743 to 0.046470 mm.

On history/33484 the 6 ms interval without an upward reaction group
during the last ascent of revision 31 is absent. Both versions of
33484 still have brief interruptions of front support. Both now show
4 ms maximum interruption under dual commands on that ascent. No
claim of continuous support follows.

Ten further local trajectories cover the eight known failures of the
revision 30 sensitivity panel and the 8 and 10 ms variants of pair/37242.
All reached the seventh step with positive joint margins and within
the thirteen original limits. The replay uses the Haswell kernel.
The earlier 10 ms failure on pair/37242 occurred on SkylakeX, so the
Haswell test alone cannot close that case. These fourteen probes are
diagnostic cases. A complete replay on both numerical environments
is required to assess the wider cohort.
