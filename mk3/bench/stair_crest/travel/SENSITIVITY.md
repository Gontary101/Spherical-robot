# Counterexamples to extrapolating crest30

The [two development runs](CAMPAIGN.md) have identical outcomes for
all 1,861 draws. This agreement does not extend to nearby inputs.
In particular, moving the initial position by just 1 mm in either
direction can turn an unassisted arrival into a loaded, stalled retreat.
The simulated physical limits and judge were unchanged in these tests.
Keep the [hardware assumptions](HARDWARE.md) and the original
[safety decision](../../../handoff/stairs.md) attached to these results.

## Repeating a climb

Of the 1,613 paired departures, 1,397 had no retry, 157 had retries on
both hosts, 33 only on B and 26 only on C. The number of retries changed
on 19 of 296 loaded guided-mass departures at 2 kg and on 40 of 520 at
4 kg. It never changed for an unloaded or historical departure. Among
these 59 departures, the median absolute duration difference was
4.248 s. In three pairs the run with more retries was quicker. Even
among the 1,554 pairs with equal retry counts, 756 arrival times
differed, by up to 4.028 s.

A local experiment on one AMD EPYC 9V74 isolated one sufficient source
of numerical variability. We saved two representations of the loaded
inertia calculated with NumPy and the Haswell and SkylakeX OpenBLAS
kernels. With the Haswell kernel throughout each rollout, we left the
original model alone, reinstalled its original moments and axes, or
substituted the other representation, its moments alone or its axes
alone. Reinstalling the original values preserved every trajectory bit
on the four selected draws. All 20 runs reached the landing inside
the thirteen limits.

| Draw | Load | Original time and retries | Other representation | Other moments | Other axes |
|---|---:|---:|---:|---:|---:|
| guided/33662 | 4 kg | 43.710 s (2) | 36.458 s (0) | 32.176 s (0) | 37.740 s (1) |
| fresh/35119 | 2 kg | 39.026 s (1) | 33.064 s (0) | 39.026 s (1) | 33.064 s (0) |
| pair/37242 | 2 kg | 32.940 s (0) | 32.940 s (0) | 32.940 s (0) | 32.940 s (0) |
| guided/33001 | empty | 33.064 s (0) | 33.064 s (0) | 33.064 s (0) | 33.064 s (0) |

The two longest discrepancies were selected after comparing the host
results. The maximum difference between reconstructed inertia entries
at 4 kg was 2.78 × 10⁻¹⁶ kg·m². On guided/33662, the first disagreement
in the settling counter occurs at 10.158 s. The estimated magnitude of
the front joint's vertical velocity contribution was 0.0235 versus
0.0473 m/s, on opposite sides of its 0.040 m/s threshold. The first
phase change differs at 10.542 s. Later, the original run waits at the
notches before steps six and seven for six seconds each. It restarts
placement at 27.926 and 36.898 s. Neither event was a retreat. This
example shows sensitivity of the hybrid controller. It does not assign
all cross-host differences to one calculation.

## One change per trial

A local plan fixed nine selected draws and twenty conditions per draw.
Each draw had a control, the other inertia representation, an identical
delay replay, fifteen single-input variations, and two longer delays.
The 180 rows include every intervention. The benchmark version of
guided/33001 has jitter and is distinct from the filmed ascent.

| Variation | Runs | Seven steps | Inside thirteen limits and seven steps | Upper stop excursions |
|---|---:|---:|---:|---:|
| Controls, alternative representation and matching delay | 27 | 27 | 27 | 0 |
| Initial x ±0.1 mm | 18 | 18 | 18 | 0 |
| Initial x ±1 mm | 18 | 16 | 16 | 2 |
| Pitch bias ±1 mrad or speed scale ±0.005 | 36 | 36 | 36 | 0 |
| Empty centre of mass x or z ±1 mm | 36 | 36 | 36 | 0 |
| Uniform friction ±0.02 | 18 | 18 | 17 | 0 |
| Replace 4 ms with 6 ms or vice versa | 9 | 8 | 8 | 1 |
| Extrapolate to 8 ms | 9 | 9 | 9 | 1 |
| Extrapolate to 10 ms | 9 | 9 | 7 | 1 |

All nine matching delay replays agreed bit for bit with their controls.
The input changes are diagnostic excursions about the selected draws.
They do not define a qualified envelope. In particular, bias changes
can go beyond the range of the original sampler.

## The last edge of pair/37307

The reference start was at x = 49.6704 mm, with no payload, uniform
friction 0.693981 and a 6 ms delay. It reached the top at 35.680 s.
All three stalls below occurred during a retreat after the main wheels
had taken over. The original controller entered retreat with the front
arm already raised. It timed out before it could finish resetting in
the notch. Each row recorded reason 3 with six completed risers.

| Sole change | Timeout | Rear upper limit exceeded by | Time beyond limit | Largest rear roller pair load |
|---|---:|---:|---:|---:|
| x −1 mm | 54.350 s | 10.694 mrad | 25.860 s | 479.43 N |
| x +1 mm | 57.184 s | 13.733 mrad | 25.764 s | 420.45 N |
| Delay 4 ms | 55.316 s | 11.299 mrad | 25.928 s | 491.72 N |

The rear load limit is 383 N. Its contact geometry can place the
load on a single roller. The −1 mm trial also reached 588.12 N at the
rear root against a 570 N limit and registered three repeat-load events
where one is allowed. A soft joint excursion gives an angle, not a
measurement of force against a physical stop.

On the −1 mm trial, 340 ms after the rear release request, the pitch
had reached 1.24 rad and speed along the estimated tangent was about
0.03 m/s. The estimated contact angle was about 4.2°. Using axle and
nosing positions in the gravity frame gives about 6.5°. This difference
corresponds to approximately 12 mm of wheel travel. The main wheels
still carried a positive reaction, but motion reversed. About 1.4 s
after release the two arm groups supported the robot with little or
no upward reaction at the main wheels. The resulting wheel slip and
rear overtravel persisted into the timeout. A test restricted to the
forward crossing would miss these forces.

Increasing friction alone by 0.02 resulted in an arrival, with front
roller excess compression of 0.151366 mm at 9.050 s while preparing
for riser two. The limit is 0.150 mm. The small excess remains a failed
check. At 10 ms the same limit was exceeded on guided/33662 by the
rear roller and on guided/33286 by the front roller. The front joint
of guided/33484 went 1.186 and 8.391 mrad past the upper stop at 8 and
10 ms respectively, despite passing the thirteen original checks.

These results falsify a general robustness claim. They neither estimate
a failure probability nor replace the blind C6 panel. The experimental
logs preserve the first rejected measurement attempt, which failed a
trajectory digest check after adding columns to the compiled rollout.
The accepted observations use only the original 78 columns. Compiler
cache state can also affect the digest. The local repeated control
and event-window checks were done with the cache already populated.
