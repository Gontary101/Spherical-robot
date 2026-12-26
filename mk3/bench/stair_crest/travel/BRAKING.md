# Rear braking when a delayed response has been observed

This optional revision follows the [last-riser reserve](RESERVE.md).
It keeps the 2 ms sampling interval, applied effort limits, controller
observations and 114 state slots, as well as the original test suite.
It does not read simulator forces, actuator delay or random seed.

## Observed violation

The selected delay trials on pair/37242 use a guided model with 2 kg
of cargo. The four delays below were replayed on an AMD EPYC 9V74
with the SkylakeX OpenBLAS kernel and a fresh compilation cache. All
scores and the full trajectory hashes matched the remote C host. The
first two delays are within the nominal bench conditions.

| Fixed lag, ms | Request to retract rear, s | Worst overlap, s | Roller | Excess, mm |
|---:|---:|---:|---|---:|
| 4 | 28.384 | 28.388 | Front inner | 0.088112 |
| 6 | 33.906 | 33.912 | Front inner | 0.102086 |
| 8 | 33.440 | 33.448 | Front inner | 0.100196 |
| 10 | 33.966 | 33.984 | Rear inner | 0.201347 |

At 10 ms the previous drive commands still deliver around +22 N·m
to the rear shaft for five more ticks after the request to retract.
At 33.976 s, −60 N·m first acts against an extending shaft speed of
3.25 rad/s. The roller approaches the face of the sixth riser as
the main wheels ascend the seventh. At 33.982 s its net force has
components of −46.55 N forward and +21.36 N upward. At 33.984 s the
force is zero but the simulated overlap is still increasing. The
judge measures 1.308264 mm with a 1.106917 mm dynamic allowance for
the observed 0.61978 m/s approach speed. The excess is 0.201347 mm,
above the 0.150 mm limit. This remains a failed trial despite arrival.

## Earlier warning as leverage diminishes

During free retraction after riser one, the revision 31 detector can
infer a slower response than either nominal history predicts. Keep
that flag in slot 39 while ascending. This slot also belongs to the
separate downhill controller. Its memory is cleared before a retreat
and the flag is cleared when that controller hands back control.

Let a be the rear link angle in the world frame, L the length, v the
positive closing speed, and w the sum of rear joint speed and body
pitch rate. The release model estimates the available deceleration
A and corresponding stopping distance D as

    A = max(1, −L sin(a) × 60 × 0.63 / 0.14)
    D = v² / (2A).

When the late-response flag is set, evaluate the rear vertical lever
arm at the position reached over the original transport allowance
plus this braking distance. At the current speed that gives

    h = 0.012 + D/v
    J = L cos(a − h w).

For a nonpositive closing speed the command is unchanged. For a
positive speed and no late response the original 12 ms prediction
remains in force. If J falls below 0.10 m, the pilot keeps the same
4 ms additional transport allowance as revision 31. Only the time of
the leverage test changes. Neither the assumed effective inertia of
0.14 kg m² nor the braking efficiency of 0.63 is a hardware bound.
Current speed and angular rates may change throughout the prediction.

## Local development replays

On the 18 selected C trials at 8 and 10 ms, the optional revision
changed seven trajectories. All 18 arrived within the thirteen limits,
with positive measured joint margins. The two pair/37242 requests
moved 4 ms earlier. Their first differing rows coincide with that
earlier release. At 10 ms the new request at 33.962 s gives 0.127143 mm
maximum excess overlap and a 38.492 s arrival. At 8 ms the value falls
to 0.089815 mm. The smallest upper-stop margins across all 18 trials
were 2.476 mrad at the front and 6.671 mrad at the rear.

These are selected, previously inspected development conditions. They
do not establish a safe delay range, cover combinations of errors or
qualify hardware. The fixed 8 and 10 ms delays remain extrapolations.

The separate Haswell rerun of the full 180-row development panel
finished all 180 trajectories within limits. Six trajectories changed
relative to the corresponding revision 31 run, all at delays of 8 or
10 ms. The nominal conditions provided no evidence of improvement to
revision 31 on the larger seven-riser cohort. A later
[approach guard](DESCENT.md) addresses those regressions separately.
