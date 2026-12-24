# First-notch pitch calibration and retreat control

See the [front support follow-up](stair_support.md) for the three failed draws and the limits of the correction.

**Bench experiments only. Stair use and film release remain blocked.** These tests use seven 128.6 × 320 mm steps with ±5 mm edge and height jitter. They reuse previously examined simulations. All control variants retain the [rear release trial](stair_transfer.md) and its tightened 250/500 N lateral counters. The C6 plant geometry and the archived evidence remain frozen.

## Guided mass, paired trials

Both runs use the same nominal 35.5804 kg empty CAD inertia table (SHA-256 prefix 5698285755351ff1), the C6 low drawer cargo and the same 628 scenario identifiers. The grip probe refused exactly the same 48 cases. Empty mass and center are fixed here. This changes probe dynamics versus the historical random mass study with 500 starts. The nominal table study cannot establish real reliability, performance with high cargo, or mechanical qualification of the guided chassis.

| Policy | Started | Top | Top within limits | Stops | Falls |
|---|---:|---:|---:|---:|---:|
| Rear timing only | 580 | 576 | 563 | 4 | 0 |
| Plus pitch calibration and retreat control | 580 | 580 | 577 | 0 | 0 |

All six rear arm collisions disappeared. Fifteen formerly unsuccessful rows passed, two retained excess compression, and one previously clean row acquired a severe front impact. The combined variant has three failed starts by the full criteria.

| Draw | Measured in simulation | Limit |
|---|---|---|
| 33027 | 0.1824 mm excess tip compression | 0.150 mm |
| 33504 | 0.2495 mm excess tip compression | 0.150 mm |
| 33277 | 1,291.80 N front root, 658.21 N tip, short transverse and repeated impact failures | 600 N root, 515 N tip and the unchanged combined checks |

A targeted 14-draw replay with five IDs outside the 628 gave 13 clean including 33081 (front root 1,080.11 → 125.13 N, excess 0.443 → 0.058 mm). The remaining 30387 hit tread 2 before the first notch, with excess 0.341 mm. Do not pool overlapping sets. An experimental early damping rule reduced that draw to 0.0445 mm in a separate study, after other versions caused a new fall, stop or impact. It is absent from both rows of the table.

## Two independent mechanisms

On a level approach the first settled notch gives a height constraint from the wheel axle to the rear roller. For measured pitch φ and rear encoder q, let a = STOW − q − φ. The predicted height residual in metres and the estimate of pitch bias are

    g = 0.2945 − 0.185 sin φ + 0.400 sin a − 0.040
    dg/dφ = −0.185 cos φ − 0.400 cos a
    bias ≈ g / (dg/dφ)

Subtract the estimated bias on later calls. The experimental observer requires a rear standing state, a lever above 0.2 m and residual magnitude below 20 mm. It clips the correction to ±0.02 rad. On the 19 selected adverse C6 traces, at least one rear roller showed compression at all 11 samples over the last 20 ms at the notch. The maximum absolute residual bias was 0.040°. The standing state alone is insufficient proof of contact. The evaluation assumes a level approach and a known loaded wheel height. Slope, tire sink and wheel radius errors can masquerade as bias. A 1° approach slope is comparable to the entire modeled pitch error.

During retreat, with the front joint near its lower stop, a falling nose can drive the roller down even with zero joint velocity. With J = L cos(STOW − q_front + φ), the vertical velocity is

    v_tip = v_z + P cos φ ω + J(ω − dq_front/dt).

Invert this relation for a target of −0.8 m/s and cap the front torque using a damped joint velocity command with gravity compensation. This is a soft target. The velocity, joint and lever gates are experimental. A controller retaining contact state during free flight still needs explicit loss-of-support detection.

On 115 selected original C6 mass draws (all retries plus stops and flagged runs), retreat control alone cleared both seventh-step root overloads. Peaks fell from 689.41 and 728.50 N to 280.22 and 290.17 N. Clean arrivals rose from 96 to 98 with no new failed rows. On 56 selected guided mass cases it improved 39 to 41 but introduced a stop on 33227 and worsened the peak on 33081 to 1,237.95 N. Pitch calibration alone on 68 selected guided draws also reproduced the 1,291.80 N impact. These are separate panels.

## Loss of front support on 33277

Local 2 ms replay reproduced the Colab result. At the second crossing the step 3 nose was inferred too close. The estimated tread spacing was 297.06 mm after the contact update, versus 326.91 mm in the simulated world. At 10.846 s the roller center was only 1.90 mm onto the flat after the 9 mm fillet. By 11.144 s pitch had increased to 24.06° and the roller reached the end of the flat. Both rollers hit the steep side at 11.452 s. The root peaked 2 ms later. Rear release and retreat came later at 11.720 and 11.738 s.

For fixed pitch and axle position, the front pivot is (x_p,z_p) = (x + P cos φ, z + P sin φ). Reaching the flat at elevation H requires |H + TR − z_p| ≤ L and

    x_p + sqrt(L² − (H + TR − z_p)²) ≥ X + RN.

The true planar shortfall reached 26.89 mm at 11.394 s despite a standing flag. A planner needs clearance throughout the pitch and axle trajectory, including map uncertainty. A later retreat response cannot prevent this first impact.

The two front contacts would require tangential-to-normal ratios of 0.713 and 0.714 at 11.360 s for purely upward support, above the simulated 0.7057 coefficient. Other supports can still balance horizontal forces. Both front rollers were airborne for 82 ms before striking. At the filtered root peak the actuator delivered only 11.88 N·m. The successful retry advanced the axle 16.45 mm farther at the same 44° pitch. This motivates limiting pitch growth relative to axle progress.

A 22-draw local test imposed a 310 mm lower spacing after observing the next nose, using the nominal physical minimum of 320 − 2 × 5 mm. This ignores scale and pose uncertainty in the map frame. Both variants had 18 clean arrivals. The root peak on 33277 remained at 1,285.38 N and excess compression rose to 0.978 mm. Reject that change.

## Limits of earlier rear release

A Tesla T4 evaluated 71,602,839 planar states in double precision. For each of nine original C6 rear strikes the calculation held the measured base path fixed for 101 samples at 2 ms, shifted rear angle by 0 to 60 ms in 2 ms steps, and varied the nose position by ±5 mm in each coordinate and pitch by ±1° on an 11 × 11 × 21 grid. The model tests the rear capsule and roller against a rounded step. At zero advance, nominal capsule gaps agreed with the 3D minimum within 0.35 mm. At 60 ms nominal minimum clearance reached 1.91 mm, yet three paths still intersected in the grid. A separate CPU calculation checked four shifts per path by sampling the link every 0.1 mm.

In full dynamics a separate link-gap braking trigger with a 20 mm reserve cleared all nine original strikes but stopped three previous successes. A 25 mm reserve produced a fall on 33286. The 30 mm variant stopped three times and also left one excess compression. The fixed-path sweep is a geometric sensitivity, never authorization to advance the command.

## Reproduction

Use a fresh output directory with each invocation. The default experiment uses the original C6 mass table. The guided-table evidence bundle supplies mass_properties.json, the scenario lists, worker and comparison scripts. The frozen controller and street router are unaffected.

```sh
python mk3/bench/stair_transfer.py --retreat /tmp/gyra-retreat
python mk3/bench/stair_transfer.py --pitch /tmp/gyra-pitch
python mk3/bench/stair_transfer.py --datum /tmp/gyra-combined
python -m pytest -q mk3/bench/test_stair_transfer.py mk3/autonomy/test_stair_survey.py
```
