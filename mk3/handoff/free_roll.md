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

## Sensitivity to allowing transient pitch

The 3° upright criterion above is a study objective. It is not a structural rating. This comparison keeps the original screen and reports the six additional runs as **failed on attitude** (exit 1). The changes are an optional pitch reference and shape trim away from zero pitch. The city controller remains unchanged. No limit in recording or mechanical evaluation has been raised.

For fixed shape, the gravity bias and first inertia column in the forward projection are a constant plus first harmonics in pitch. Evaluate them at zero and ±π/2 in private model data, then invert the same scalar moment equation at the target pitch. The latter two points are algebraic basis evaluations only. The acceleration ramp schedules the pitch target, which returns to zero for cruise. Tests independently evaluate the full mass matrix and bias at nonzero pitch. The regulator remains linearized near the upright posture.

At the empty forward split limit with mast up, the mass centre is 18.24 mm below the axle. Nose up moves it forward. With 4 kg at z = +240 mm it is 7.86 mm above it. The useful pitch sign reverses. Near the change of sign, the control authority from tilting almost vanishes. Identify the loaded mass distribution before scheduling pitch. The angular range itself says little about tip clearance. On a 295 mm axle height, at 15° pitch the two fixed 169° arms would leave just 9.55 mm, horizontal arms 103.59 mm, and the sampled open family at least 93.89 mm. The dynamic cases below coordinate arm split with pitch. Use actual tip positions for obstacle checking.

All options below are added to the same probe command. Positive tilt is nose up on launch and nose down on braking. The acceleration and braking profiles also change, so the results compare policies, not isolated effects of the angle.

| Trace | Options | Time to 1.95 m/s from start command (s) | Peak pitch ° | Forward travel after brake command m | Reverse cm |
|---|---|---:|---:|---:|---:|
| tilt12 | `--tilt 12 --acc .18 --brake .39` | 12.126 | 12.14 | 7.28 | 0.20 |
| tilt14 | `--tilt 14 --acc .21 --brake .42` | 10.608 | 14.15 | 6.91 | 7.14 |
| combined | `--tilt 14 --acc .21 --brake .39` | 10.608 | 14.15 | 7.29 | 0.86 |
| mixed | combined plus `--mu .5 --kick 2 --yaw-rate -.45` | 10.522 | 14.12 | 7.28 | 1.32 |
| cargo12 | `--tilt -12 --payload 4 --acc .10 --brake .31` | 20.372 | 12.14 | 8.63 | 0.69 |
| cargoMixed | cargo12 plus `--mu .5 --kick 2 --yaw-rate -.45` | 20.416 | 12.17 | 8.62 | 0.24 |

The combined empty run is a useful candidate for open space. Stopping 0.37 m later than tilt14 reduced cumulative rollback by 6.28 cm. Roll remained below 0.16° across the six tilted runs, the tips always cleared the plane in drive mode by at least 151 mm and both tyres had contacts throughout. In the combined run, pitch was within 1.06° over the full 12 s cruise and within 0.15° over its final 10 s. Limits of this evidence include the ideal state, prescribed load and test surface. The actual field of view, LiDAR deskew, actuator thermal duty, payload retention, rough ground, emergency deceleration and closed-loop recovery have not been qualified.
