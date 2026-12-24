# Rear tip release from relative contact kinematics

**Keep the street planner closed to stairs.** These are new development runs on archived draws. The frozen C6 controller, [original failed qualification](stairs.md) and its historical claims are unchanged. The experimental patch is applied only to a separate simulation copy. There is no physical test, descent qualification or new independent proof.

## What changes

An axle speed is not the closing speed of a roller on a moving arm. In the ascent controller, positive φ is nose up, q is the rear joint reading, a = STOW − q − φ and P, L are the pivot distance and arm length. Differentiating the x coordinate gives

    x_tip = x − P cos φ − L cos a
    v_tip = v + P sin φ φ' − L sin a (q' + φ')
    c = max(v_tip, 0)
    lead = c Δt + c² / (2 A)
    A = max(1, −L sin a × 0.5 × lift / 0.14)

In 184 archived releases on steps two through seven the median closing speed divided by axle speed was 1.88. At the fifth step in 33286 the measured speeds were about 0.95 and 0.51 m/s. The horizontal clearance estimate was 42.0 mm versus 64.6 mm in the plant. The instantaneous support impulse matters because a [centre-of-mass crossing can reverse](stair_viability.md).

The new lead estimates travel during torque latency plus a constant-braking distance. The old lead was 0.06 times positive axle speed. The patch replaces that term at the rear force taper, the last speed check and the release condition together. Δt = 8 ms covers up to 6 ms torque delay and one 2 ms sample. The rear joint inertia with the base constrained is 0.13662 kg m² in the nominal C6 mass matrix, rounded to 0.14. The half-torque assumption and 1 m/s² denominator floor are unverified. The latter can overestimate braking near zero lever. This is a local approximation, not a bound on how a moving base and contact forces change the tip acceleration. Geometry bias, slip, tire hysteresis and pitch acceleration can all change the available clearance.

An alternative applied a pitch-damping impulse before unloading. It suppressed the known fall but left a hard stop, and changing a pitch threshold by 0.01 rad overloaded the front arm. It was rejected. An intermediate implementation of the tip rule also changed the zero-gain baseline through floating-point sensitivity. Its figures are excluded below. The simplified controller was recompiled and retested independently, SHA-256 prefix 719366968ead527b.

## Paired development results

Seven 128.6 × 320 mm steps with independent edge and elevation jitter of ±5 mm. The historical mass, delay, map, friction, cargo and other uncertainty draws come from C6. The 4 kg drawer load in the stair model sits below the axle, unlike the high payload in the flat-floor pitch study. All 628 archived draw identifiers were retained. Refusals matched per seed. The new runs tighten the lateral impact counters from 260/520 to 250/500 N. All other screening limits remain active.

| Set | Draws | Started | Reached | Within all limits | Falls | Hard stops |
|---|---:|---:|---:|---:|---:|---:|
| p1 | 123 | 100 | 100 | 97 | 0 | 0 |
| p2 | 127 | 100 | 100 | 98 | 0 | 0 |
| p3 | 127 | 100 | 100 | 98 | 0 | 0 |
| p4 | 108 | 100 | 99 | 92 | 0 | 0 |
| n | 143 | 100 | 99 | 96 | 0 | 0 |
| Total | 628 | 500 | 498 | 481 | 0 | 0 |

Historically 495 reached, 478 passed all original checks and one fell. The trial stopped below the top in 33642 and 33940. Seventeen arrivals had violations. Nine had body contact, six excess overlap, two front root and associated absolute impact flags (33220 at 689 N and 33704 at 729 N against 600 N). The absence of falls does not clear these. On 33286 the rear root peak fell from 1,970 to 377 N. The earlier trajectory also changed, so this is not recovery from the identical fifth-step state.

The 14-draw hard panel moved from five clean arrivals to 13, with one refusal unchanged. Varying speed scale by ±0.5 percentage point, swapping 4/6 ms delay and varying friction by ±0.02 one at a time around 33286, 33081 and 33901 gave 15/15 clean arrivals versus 8/15. Inputs are clipped to the sampled ranges. Two Colab jobs checked the simplified implementation. A separate local build matched the 14 remote results on status, violations and four force peaks within 1 µN. A 48-draw screen on Colab matched the larger campaign on all 43 common draws. These targeted panels overlap.

**Nominal guided mass sensitivity.** Keeping the C6 geometry, setting the empty mass and mass distribution to the 35.5804 kg guided table, retaining the sampled cargo, grip, pose and measurement errors on the 14 hard draws, gave 12 clean arrivals versus 10 for C6 control on that same table. The acceptance of the grip probe also depends on the dynamics. Here all 14 began. In 33081 the trial stopped after five steps, with 1,080 N on the front root, 873 N on an edge, 0.443 mm of excess overlap and a repeated-impact violation. In 30387 it reached the top with 0.341 mm of excess overlap versus 0.15 mm allowed. Those are release blockers. The nominal table study does not replace the full mechanical uncertainty distribution.

## Entry and reproduction

[stair_survey.py](../autonomy/stair_survey.py) provides an opt-in simulation factory. For each of seven observed edges it requires the entire measurement interval relative to the first nose and the ground datum to stay inside the generator box. The first nose uncertainty enters each subsequent x difference. A common translation cancels. Heights and x positions are cumulative, so a sequence of locally plausible risers can fail. The approach distance including uncertainty must fit 0.8–1.0 m and the floor slope must be within 1°. Missing edges, standard deviations used without a defensible error bound, and unknown surface grip cannot justify entry. The existing two-edge reader alone cannot certify this survey. The geometry gate is separate from the benchmark, which never filters out a known draw.

From the repository root in the pinned environment, use a fresh directory. Adding `--reference` builds the original C6 controller with identical diagnostic limits.

```sh
python -m pytest -q mk3/bench/test_stair_transfer.py mk3/autonomy/test_stair_survey.py
python mk3/bench/stair_transfer.py /tmp/gyra-transfer
cd /tmp/gyra-transfer
N=7 TREAD=best J=1 LOAD=4 MUR=.66,.75 python cl.py up 128.6 320 tables/cma1.npy 1 33286
```

The evidence archive contains the per-draw records, original table, isolated worker inputs, audit and the local sensitivity runner. No full-size steps, human proximity, unmeasured geometry or physical use are covered.

## Sensitivity of the two remaining guided-table failures

Holding the other simulated inputs fixed, a one-factor replay with speed scale errors 0, ±0.5%, ±1.5% and ±3% got all 14 cases to the top. One exceeded the overlap criterion (30387 at +0.5%, 0.15080 mm versus 0.15). Seed 33081 originally failed at +2.9893% but passed at +3%. The result is highly sensitive and non-monotone. The grid cannot be used to replace the original failing draws or to assert that calibration alone resolves the contact problem.

See [pitch calibration and retreat experiments](stair_datum.md) for the later paired 628-draw guided-table results, controls and remaining impact failures.
