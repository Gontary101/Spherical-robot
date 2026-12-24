# Upright cruise on two drive wheels

Experimental bench, separate from the supported controller in the city. Both arms are clear and act as moving counterweights. Their tips remain outside the sphere. The sensor mast stays up. This study makes no assumption about the internal design of another robot.

## Model and controller

Use generalized speeds (v, pitch rate, front joint rate, rear joint rate). Forward no-slip motion imposes wheel joint speeds v/R minus pitch rate. Let P be that projection. The reduced inertia H = Pᵀ M P retains both armatures. At zero speed the projected gravity bias is g = Pᵀ bias. For prescribed acceleration a and steady shape the required free-space generalized effort is f = H[:,0] a + g. A total drive torque u acts through (1/R, −1, 0, 0). Rolling loss acts on absolute wheel spin. Eliminating u gives

    −f_pitch − R f_forward = M_total g_earth b tanh(v_ref / 0.07)
    qF = 1.96 + d, qR = 1.96 − d, −0.76 ≤ d ≤ 0.76

The right side smooths the sign of the resistance moment near rest. Its 3.82 mm lever b comes from the tyre model. Interpolate on 153 shapes and reject an infeasible reference. The [independent rigid-body calculation](attitude.md) uses a slightly different midpoint (1.95 rad). The [mast and tip movement check](arms_clear.md) covers the open poses.

A continuous Riccati solve about the central posture penalizes pitch, arm travel, speed error, three rates and integrated speed error. Weights are tuning choices. The gain is fixed for each known payload. Wheel speed comes from encoders and pitch rate. The heading loop applies differential torque. The test uses ideal angles and rates, with no delay, and measured simulator velocity only for scoring the two-wheel manoeuvre. Initial supported transfer uses the existing WBC and full simulator state. Its Body model uses the standard inertia table with mass and height correction. Drive design uses the supplied CAD mass table. There is no kinematic override, external support, contact suppression or trajectory reset.

## Reproduction

From the repository root, supply the exported mass file (SHA-256 prefix 5698285755351ff1). Logs and full-rate arrays are in the evidence archive under balance. Each row is an independent run starting stationary, on a level plane, 2 ms integration. Use the same software versions as mk3/requirements.txt.

```sh
python -m pytest -q mk3/bench/test_free_roll.py
M=mk3/out/mass_properties.json
python mk3/bench/probe_free_roll.py "$M" empty.npz
python mk3/bench/probe_free_roll.py "$M" loaded.npz --payload 4 --acc .065
python mk3/bench/probe_free_roll.py "$M" perturbed.npz --mu .5 --kick 2 --yaw-rate -.45
python mk3/bench/probe_free_roll.py "$M" fast.npz --brake .30
python mk3/bench/probe_free_roll.py "$M" cargo.npz --payload 4 --acc .065 --brake .29
python mk3/bench/probe_free_roll.py "$M" wet.npz --mu .5 --kick 2 --yaw-rate -.45 --brake .30
```

Stand for 1 s. Lift on a two-second cubic using the existing ordering guard. Switch to free control at 4 s. Begin acceleration at 5 s, reach a 2 m/s reference, maintain 12 s with a 1.8 rad turn, brake and hold. Ramp acceleration up and down over 2 s each. Perturbed runs use lower friction, mirrored turn and 2 N·m about the world y axis for 100 ms during cruise. The cargo model places a rigid 4 kg mass at z = +240 mm with collisions disabled for that mass. Its packaging is unverified. The run named wet changes the friction coefficient only.

| Run | acceleration / deceleration m/s² | Mean cruise m/s | Peak pitch ° | Tip gap ≥ mm | Forward travel from brake command m | Reverse travel cm |
|---|---:|---:|---:|---:|---:|---:|
| empty | .085 / .20 | 2.008 | .616 | 268 | 12.24 | 4.9 |
| loaded | .065 / .20 | 2.012 | .632 | 252 | 12.26 | 6.9 |
| perturbed | .085 / .20 | 2.006 | .585 | 270 | 12.16 | 2.6 |
| fast | .085 / .30 | 2.008 | .669 | 268 | 8.84 | 11.0 |
| cargo | .065 / .29 | 2.012 | .560 | 252 | 9.08 | 7.5 |
| wet | .085 / .30 | 2.006 | .459 | 270 | 8.81 | 1.0 |

Peaks rounded up and clearances down. In every case the last auxiliary floor contact is at or before 1.032 s. From 4 s both tyres have geometric contacts on every step, no other part touches the floor, all measured tip forces are zero and there is no observed arm or mast interference. Maximum roll stays below 0.16°. The minimum joint angle is 1.205 rad (guard 1.15). The solver does not enforce that guard on the feedback correction. This is a monitored result. Peak main-wheel in-plane load during free control is 278.42 N or less in these cases. No actuator clips. Each final second stays below 0.009 m/s. These are development checks. They do not address slope, tip impact, battery draw of onboard systems, emergency stopping or fatigue.

## Integration decision

Reaching 1.95 m/s takes 23.91 s empty and 31.04 s with cargo from acceleration command. The first fixed-arm trials produced excessive pitch. Ignoring trim and asking for 0.11 m/s² with cargo entered the mast guard. Dynamic trim improves the trade but acceleration and braking remain weak. The stronger brake shortens the manoeuvre at the cost of more rollback on the nominal run. For example, stopping from 2 m/s in 2 m would require at least 1 m/s² mean deceleration even without latency. That is far beyond the [available steady moment](attitude.md).

The mode cannot be enabled in the street until evidence supports braking range, a return to supported drive, robust angle and speed estimation, limits for unknown load, tyre properties, grade and contact transitions, and sensor and obstacle clearance for the swept arms (up to 625 mm from the axle). A real controller needs reference management and safe fallback on saturation. The supported skate limit is irrelevant once tips are in the air. Retain all [structural load criteria](load_basis.md).
