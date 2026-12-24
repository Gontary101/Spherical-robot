# Stair transfer after the rear arm lifts

**Keep the stair controller frozen.** This offline C6 calculation gives a necessary angular impulse for a proposed transfer. Passing the test leaves the transfer unresolved. The [historical proof](stairs.md) still failed, with one fall in 500 starts. There are no new qualification seeds, controller changes or hardware measurements.

## What failed at the fifth riser of 33286

The release command at 22.820 s still had 127.16 N of resultant rear contact force. The first unfiltered sample below 1 N came 10 ms later. The previously reported 38 ms refers to **both** tips below 10 N after filtering at 15 Hz.

The whole-robot centre of mass first passed the riser plane at a sampled time of 23.268 s, moving forward at only 0.0231 m/s. Its maximum sampled advance before retreat was **0.237 mm** at 23.286 s. Even then the main wheel contacts exerted −4.095 N·m about the fixed axis defined below. Gravity supplied only +0.091 N·m and neither tip carried load. At that instant it would take 10.68 mm of forward centre offset to balance that same wheel wrench. This is an instantaneous comparison. Moving the centre would also change the wrench.

The axle came no closer than 33.873 mm short. At retreat onset at 23.310 s it was 34.051 mm short. The centre crossing therefore supplies a counterexample to treating that event alone as completion. The submillimetre crossing is a property of the sampled simulation, far below the stair measurement errors.

## A necessary angular impulse

Let x point uphill and z up. Use a fixed transverse axis through O = (riser x, upper tread z − r), with r = 9 mm. Write the centre of mass relative to O as (−b, h) and its velocity as (u, v). Let K be the world-y angular momentum about the centre, including every body, with forward wheel spin positive. Let τ be the sum of external contact moments about O, including any contact couples. With constant mass m, gravity g and no other forces,

    L = K + m(h u + b v)
    dL/dt = τ − m g b
    d(m b/h)/dt = (K − L)/h².

These identities allow moving arms, wheel slip, changes in height and lateral motion. Motors exchange momentum among the bodies. They affect K and the contacts, without a separate external torque term.

For an ideal rounded nosing the contact relative to O is r(1−sin a, cos a), where a is the angle from vertical towards the approach side. Resolve force into N along (−sin a, cos a) and F along (cos a, sin a). The moment is

    r [(1−sin a) F − N cos a] ≤ 0

for 0 ≤ a ≤ π/2 and |F| ≤ N, since sin a + cos a ≥ 1. A tip on the next flat tread at least d+r ahead, height H+r, contributes at most [μ(H+r)−(d+r)] times its upward force. This is negative for the nominal stair and μ ≤ 0.85. With only these ideal contacts and no couples there is no positive contact assistance after unloading. Soft contacts, the other tread, extra supports and a different contact geometry require their actual moments. The replay sums the simulated wrenches directly.

Consider the **first** arrival at b = 0 from b > 0 by time D, with u ≥ U ≥ 0. Assume h ≥ c > 0 throughout. Put

    λ = sqrt(g c³),   a(t) = λ/h²,   w(t) = exp(−∫₀ᵗ a(s) ds)
    S = L − λ m b/h.

Differentiation gives

    (w S)' = w [τ − a K − m g b (1 − (c/h)³)].

At the first arrival T the following equality holds in N·m·s.

    S(0) + ∫₀ᵀ w τ dt = K̄ + ∫₀ᵀ w m g b (1 − (c/h)³) dt + w(T) m h(T) u(T)
    K̄ = w(T) K(T) + ∫₀ᵀ w a K dt.

The weights in K̄ sum to one. Any pointwise K ≥ k implies K̄ ≥ k. Alternatively bound the weighted average directly. The height term is nonnegative, and w(T) ≥ exp(−D sqrt(g/c)). Thus the positive contact impulse must obey

    ∫₀ᵀ w max(τ, 0) dt ≥ max(0, k + m c U exp(−D sqrt(g/c)) − S(0)).

An upper bound on the available **undiscounted** positive impulse also bounds the left side. If that capacity falls below the requirement, this particular target and envelope are impossible. A zero requirement cannot establish feasibility. The constant-height solution with constant K and τ = 0 gives the limiting speed sqrt(g/h) b for eventual arrival, with equality approaching the plane only asymptotically.

The function `assistance_range` in [stair_viability.py](../autonomy/stair_viability.py) holds m, h and the envelope fixed. The unclipped deficit is affine in each of b, u, v and K separately. Evaluating box corners and then clipping yields exact extrema over those initial uncertainties. The lower endpoint excludes the whole box if above capacity. The upper endpoint gives the largest necessary impulse over the box. Neither supplies a controller.

## What the historical sample says

The [earlier study](research.md) selected 41 nominal draws, including known failures. Ten refused for friction. The 31 starts contain 184 rear releases on steps 2–7, including retries. Step 1 has a different support geometry. There were 179 transfers without retreat and five retreats on three seeds. The phase labels follow the frozen recorder. Loads, success of the entire flight and crossing this plane are separate outcomes.

For a **sensitivity case**, set c to the current height, D = 0.300 s from the evaluated sample, U = 0.25 m/s and k = 0. The error box uses ±5 mm on b, ±0.03 m/s on both velocities and ±0.10 N·m·s on K. These are exploratory choices after viewing historical data. They are neither calibrated error bounds nor release thresholds. Each comparison uses simulated state. Negative offsets use hindsight to locate the command.

| Start and initial state | Retreats needing positive assistance | Other transfers needing positive assistance |
|---|---:|---:|
| 100 ms before command, nominal | 5 / 5 | 177 / 179 |
| 100 ms before command, even best corner | 5 / 5 | 134 / 179 |
| At command, nominal | 2 / 5 | 0 / 179 |
| At command, even best corner | 0 / 5 | 0 / 179 |
| At command, at least one corner | 5 / 5 | 0 / 179 |

The two positive nominal requirements at command are retries of 33081 and 33901, 0.465 and 0.387 N·m·s. Both began retreat only 20 ms later, while the rear tip still carried load. These censored trajectories cannot establish how much assistance another controller could have obtained. The three initial retreats, including the fall, have zero nominal requirement at command. Their initial S values are 0.402, 0.758 and 0.866 N·m·s, versus 1.342–5.688 for transfers without retreat. This separation is retrospective and does not justify tuning a threshold.

The target and envelope matter. Six of 179 other transfers reached the plane slower than 0.25 m/s. Eight had instantaneous K below zero after command, and one had a negative discrete weighted mean. The sampled h never dipped below its start before the audit endpoint. The rear support is still contributing at the command. From the first sample with an unfiltered rear resultant below 1 N to the audit endpoint, all 182 such windows had zero positive net contact impulse. The two short retries had no such sample. On 33286 the wheel moment alone consumed 0.569 N·m·s of weighted impulse over this interval.

A controller would need a causal estimate of the time left in support, actuator delay, a bound on future K and a contact capacity under the load limits. It would also need a verified option to remain braced and a terminal set beyond the wheel crest. This study establishes none of those guarantees.

## Numerical checks and reproduction

[stair_viability_replay.py](../autonomy/stair_viability_replay.py) replays the archived applied torques through C6 with the one-way clutch and historical tyre law. It checks the drawn geometry, mass, nuisance vector, loading and friction. Axle position and velocity matched exactly at all 545,614 pre-step samples of the 31 starts. MuJoCo supplies the subtree centre, velocity and angular momentum. Wrenches come independently from each robot–world contact, transformed to world coordinates. The output contains 38,220 samples from 100 ms before each release through crossing-mode exit or retreat.

The audit stops at the first sampled centre crossing or the end of the window, whichever comes first. The maxima in `max_com_mm` and `max_axle_mm` use the entire window. At an endpoint short of the plane, or with a slight overshoot, the terminal term is w(S−K). The continuous bound above applies to the actual first arrival. The sampled audit uses a discrete balance adapted to semi-implicit integration. With Δ = 2 ms and subscript + denoting the next sample,

    α = λ Δ/(h h₊),    w₊ = w (1 − α)
    Δ(m b/h) ≈ Δ (K₊ − L₊)/(h h₊).

The approximation uses the new velocity for the position increment. Weight old contact moments by w Δ, new K by w α, and add w(T) K(T) to the mean. Sum the elevation term w Δ m g [b − b₊ c³/(h h₊²)]. The largest absolute weighted residual over 550 windows was 0.00205 N·m·s. The separate unweighted check of ΔL against contact and gravity impulses gave at most 0.00316 N·m·s. This checks internal consistency at the recorded time step. It does not bound physical model error or time-discretization bias.

Run from the repository root in a clean environment. The compact audit needs NumPy. Full replay uses the 2 ms `traces` directory generated by `replay.py` from `research/stair-study.zip` in the pre-render review archive, Python 3.13.5, MuJoCo 4.2.0, Numba 0.68.1 and NumPy 2.5.3. Use a new output name on each run.

```sh
export OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1
python -m pytest -q mk3/autonomy/test_stair_viability.py
python mk3/autonomy/stair_viability_replay.py /path/to/stair-study/traces samples.csv.gz
python mk3/autonomy/stair_viability.py samples.csv.gz audit.csv
```

With the supplied `samples.csv.gz`, skip the simulator command. The columns `need_Nms`, `low_Nms` and `high_Nms` are the nominal and two extreme continuous lower bounds. The measured impulse columns describe the sampled trajectory only.
