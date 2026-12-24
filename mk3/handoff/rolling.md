# Straight two-wheel run and braking

**Closed course, level asphalt, no payload.** The guided campus take starts at rest with the mast up. The leg tips carry load before the lift. The robot drives and stops on its two main tyres alone. The bench reserves a known clear strip from (−1.05, −45.5) towards increasing y in the static campus. It has no obstacle avoidance, traffic, people or unknown edges. Never use these speeds on an unsurveyed route.

## Reproduce

Use the repository Python environment and run the following from the root with a fresh output directory. The reference run used Python 3.13.5, MuJoCo 4.2.0, NumPy 2.5.3 and SciPy 1.18.1. The last geometry checks need the matching guided `robot.glb` and `robot.json` in `mk3/out` or the directory named by `ROBOT`. The joint check also needs python-fcl.

```sh
unset GYRA_MK3_MASSES
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
p=mk3/bench/rolling
python "$p/tests.py" -v
python -u "$p/take.py" run --seed 1
python -u "$p/audit.py" run
python -u "$p/clearance.py" run
python -u "$p/framing.py" run
python -u "$p/sensitivity.py" variants
FILM_OUT=run/film python -u mk3/demo/film/joints.py run/rolling.json
```

The nominal run uses `campus.robot`, 35.5804 kg from the guided model at `30a80e1`, the standard tyre law 2.4 best, effective drive tyre friction 0.9 and a 2 ms integration step. All physical objects in `campus.geoms()` are present. The campus solids fingerprint is `c4d776f242a5`. The friction of the asphalt geom is 0.8. The tyre's higher priority sets the contact coefficient.

The dedicated controller uses a separate design model for its free-rolling gains. For each tick it sees only the delayed inertial vertical, angular rates, accelerometer and encoders. It discards the synthetic localization fix and absolute heading. The initial local heading is zero. Gyro integration supplies subsequent headings. The existing estimator serves the supported phase. WBC lifts both arms over two seconds with the ordering guard. At 4 s the existing FreeRoll regulator takes over. Its speed feedback uses relative wheel speed and pitch rate. The reference starts at 5 s with 0.08 m/s² acceleration, a 2 m/s plateau from 32 to 35 s and 0.28 m/s² deceleration. Acceleration changes over two seconds at each end. The final reference is stationary with both arms raised.

## Nominal evidence

| Quantity | Observed |
| --- | --- |
| First speed of 1.95 m/s | 30.362 s from the start, 25.362 s from the command |
| Cruise minimum, mean, maximum | 1.9951, 2.0054, 2.0207 m/s |
| Maximum absolute pitch and roll over 52 s | 0.840° and 0.084° |
| Path length and maximum lateral drift | 42.498 m and 88.9 mm |
| Speed at brake command, furthest excursion from there | 1.9954 m/s and 9.307 m |
| Integrated forward and reverse travel after brake | 9.325 m and 93 mm |
| Continuously below 0.02 m/s | From 48.292 s, 13.292 s after brake |
| Final second | At most 0.0093 m/s, pitch within 0.451° |
| Last tip load and two-wheel check | Last nonzero normal at 1.022 s, then both tyres loaded on all 24,000 free-control steps |
| Left and right tyre normals during free control | 116–246 N and 111–241 N, lighter side at least 39.78% |
| Maximum tangential to normal ratio per wheel | 0.071, based on the resultant at each tyre |
| Peak 100 Hz left and right wheel load, entire run | 434.90 and 431.98 N during settling, no overloads |
| Closest simulated free tip, minimum joint angle | 295.23 mm, 1.315 rad against the 1.15 rad mast guard |
| Rigid CAD floor clearance while balancing | 268.0 mm at the arms, 62.77 mm at the central body |
| Minimum fore-aft separation from the mast | 98.99 mm over all balancing samples |
| Electrical drive energy | 586.67 J or 0.163 Wh, including 48.21 J copper loss |
| Peak drive power, C7 two-pack model | 39.73 W, 0.826 A peak, 47.946 V minimum |

The energy integral adds positive shaft work and copper loss. Negative shaft work of 8.94 J has no regeneration credit. Computers, mast, sensors, power electronics and other consumers are outside this model. C7's original voltage and current law at the same shaft speeds gave exactly the same four output torques at all 26,000 steps. No motor clipped. The observed RMS speed error was 2.45 mm/s and maximum pitch estimation error 0.306°. Sensor delay of 5 ms becomes 6 ms on the sample grid. Replay on a shared logical CPU took 0.13 ms median and 4.64 ms at the 99th percentile per control tick. Hardware deadlines remain unverified.

## Evidence layout

The unmodified Recorder file is `rolling.json`, with 3,121 samples at 60 Hz. `raw.npz` holds 26,000 rows. The loop records packets, estimates and commands before comparing any output. The scoring history is separate from controller inputs. `checksums.json` binds both files. `candidate/` contains the exact control, specification and simulation sources for separate release review.

| Array | Columns in order |
| --- | --- |
| imu | Sensor timestamp, measured vertical in body axes, gyro xyz, acceleration xyz, wheel rates L/R, front/rear arm positions and rates, mast |
| observed | Estimated speed, pitch, roll, yaw rate, swing, pitch rate, integrated heading |
| reference | Forward speed, acceleration, yaw rate |
| command, applied, post_speed | Four values in left wheel, right wheel, front arm, rear arm order |
| position, velocity | Pre-step base xyz and quaternion wxyz or linear and body-angular rates, then four motor angles or rates |
| force | Left, right, front, front inner, rear, rear inner. World xyz resultant and summed normal in N |
| tip_gap | Height above asphalt of each of the four rollers less its model radius |
| checks | Cumulative electrical joules, arm interference, bound on loose-object displacement, mast height |
| boxes, names | Initial collision bounds and corresponding object names, excluding asphalt and robot |

The audit regenerates commands, estimates and references from the 17-field packet stream with exact equality. It checks all motion and contact samples, reconstructs energy and loaded battery limits, compares compiled inertias and source hashes, and applies the film's trajectory, load, edge and claim tests. Geometric checks use the guided GLB with SHA-256 `a4467415e009dd582fcfd89079451c39b436850da741e1f99893b5dc9be7b6f2`. Full-rate support functions include measured roll and pitch. Bounding the spinning tip meshes at any angle gives an overall 626.64 mm radius. The 630 mm screening radius leaves 369 mm to the nearest reserved lane boundary after a conservative allowance for loose objects.

## Proposed film insertion

`shot.json` describes a 16 s closed-course demonstration at 24 fps. The first frame at 33.5 s reads 2.005 m/s. Brake begins at zero-based frame 36. The last twelve frames stay below 0.02 m/s. A 15 s cut ended during residual motion and exceeded that limit. The longer shot preserves the full stop. The camera travels beside the robot and turns from slightly ahead to slightly behind it as speed falls. The proposed overlay uses measured speed. Avoid describing the manoeuvre as emergency braking or autonomous street travel.

The bench supplies `film/baked.json`, `film/cameras.csv` and `film/exposures.csv` for assembly review. Each exposure is checked at opening, centre and close against CAD silhouettes. At all 1,152 sampled camera instants, the outer robot silhouette clears every frame edge by at least 178 px, with at least 115 px of projected separation between each tip and both tyre silhouettes. The box enclosing the viewing path and the robot clears the nearest modeled obstacle by 2.05 m. The separate joints check matched the recording and GLB fingerprints `48fa7e1003afc519` and `73b2407412e878d5`. It found no moving pair deeper than 1 mm in 27,859 evaluations at spacing of at most 4 mm. These results apply only to that mesh. After a rebuild, regenerate the mass table, compare the inertias, then repeat clearance, joint and camera checks with the new files. A changed plant also requires new dynamics and replay. Dressing and camera visibility in the Blender scene still need independent checks. No shared film or scene file is edited. Final use needs a separately approved release of the candidate, frozen CAD, matching campus, loose-leaf and full camera verification. The current `filmspec.fit` still reports missing frozen CAD.

## Steady limits

The additional sensitivity script isolates the same asphalt box for separate diagnostic runs. For each end of the allowed arm split it computes the pitch-axis moment after eliminating the drive torque as in [the free-roll derivation](free_roll.md). With saturated rolling resistance and zero pitch, steady forward travel in this attitude family admits approximately −0.3563 to +0.1223 m/s². At the requested acceleration, only 0.486 N m remains at the positive split limit. An extra opposing force at axle height of 1.65 N exhausts that idealized reserve. The braking side has 0.876 N m or 2.97 N. These figures assume level ground and fixed shape. Arm accelerations, grades and mass-position errors all change the available moment.

## Load and centre-of-mass uncertainty

Run `python mk3/bench/rolling/reserve.py reserve.json`. This calculation uses the simulated mass centre for the limiting shape and the two transverse wheel inertias. At a fixed arm configuration let x and z be the horizontal and vertical mass-centre offsets from the axle at the given pitch, h the uphill grade angle, R the loaded radius, b the rolling loss lever, J the total wheel inertia and M the total mass. The moment available about the contact line at forward acceleration a is

    M g (x − R sin h − b cos h) − a [ M (R + z cos h − x sin h) + J/R ].

Evaluate the forward split at +0.08 m/s² and the rearward split at −0.28 m/s². Reverse the sign for braking and divide by R to express the reserve as an equivalent opposing force through the axle. The calculation agrees with the projected mass matrix and gravity bias to 0.000001 N m at all tested level-ground angles. Pitch and grade are separate. The model omits the changing angular momentum of the arms and body during transients. The resulting limits are steady estimates.

| Load about the axle | CG height at forward split, mm | Acceleration reserve, N | Brake reserve, N | Uphill limit at +0.08 m/s² | Shorter profile acceleration reserve, N |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty | −18.24 | 1.649 | 2.971 | 0.271° | 1.798 |
| Raise base mass centre by 10 mm | −11.94 | 1.588 | 2.758 | 0.261° | 1.528 |
| Lower base mass centre by 10 mm | −24.54 | 1.710 | 3.184 | 0.281° | 2.069 |
| 2 kg at +240 mm | −4.50 | 1.105 | 2.209 | 0.172° | 0.783 |
| 4 kg at +240 mm | +7.86 | 0.561 | 1.448 | 0.083° | −0.233 |
| 4 kg at +120 mm | −4.27 | 0.691 | 1.903 | 0.102° | 0.347 |
| 4 kg at −120 mm | −28.52 | 0.951 | 2.814 | 0.140° | 1.506 |

A backward shift of the empty vehicle's total mass centre of only 1.394 mm consumes its steady drive reserve. An equivalent increase in the loss lever has the same effect. Pitch errors of ±0.35° alone move this reserve between 1.517 and 1.780 N. An elevated load can reverse the useful sign of inclination. Payloads here are centred, rigid, collision-disabled test masses. Their mechanical fit and restraint have no qualification.

## Experimental reference governor

The following commands create independent diagnostic files. The nominal controller and proposed shot are unchanged.

```sh
python mk3/bench/rolling/envelope.py study nominal governed governed_imu heavy
python mk3/bench/rolling/envelope.py study grip poor bias delay extra half lowcg raised
python mk3/bench/rolling/envelope.py study governed_grip governed_extra governed_heavy
python mk3/bench/rolling/envelope.py study route
python mk3/bench/rolling/compare.py run compare.json study
```

All cases use the same initial pose and asphalt collision box. The `route` case uses the full campus. Other sensitivity cases remove the distant scenery. The controller assumes an empty chassis even when the plant has a load. An independent scoring model knows the actual mass distribution. The declared 3° pitch and roll, 1.15 rad joint guard, zero tip force in free control, continuous positive tyre normals, no command clipping, 0.05 m/s mean cruise error and 0.02 m/s final-second hold criteria still apply. Only the original filmed trial has the full Recorder and independent sensor replay.

The empty-vehicle governor aims for 1.55° nose up on launch and nose down on braking, returning to zero pitch on the plateau. It limits acceleration magnitude by the endpoint moment at the reference pitch and both extremes of measured pitch ±(0.35° + 12 ms times the absolute pitch rate). It budgets 0.48 N m or 1.63 N of steady reserve, uses full rolling loss on launch and discounts available rolling drag on braking using the lower of measured and commanded speeds less 0.025 m/s. The latter must stay nonnegative. It integrates the bounded acceleration at 500 Hz, with targets +0.091 and −0.305 m/s² and 1.5 s nominal transitions. As commanded speed approaches the target the regulator decreases acceleration according to how much speed change remains. The measured angle and rate feed the ordinary regulator throughout.

## Measured sensitivity and decision

For each run, evaluate the steady moment at the simulated pitch and speed with the *commanded* acceleration. Report the lowest signed equivalent force during acceleration above 0.001 m/s² and during deceleration below −0.001 m/s². Rolling resistance varies with speed according to the same tanh law as FreeRoll. `compare.py` cross-checks these minima and estimates planar speed from successive 2 ms positions. Hold is the maximum over the last 500 intervals. The separate `audit.py` uses directly recorded velocities for the filmed candidate. Peak pitch is the absolute physical angle during free control. Brake distance is the largest displacement from the start of braking. Cases with an incomplete profile end at the first guard violation.

| Case | Path, m | Brake, m | Pitch, ° | Drive / brake reserve, N | Hold, mm/s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Campus recording | 42.498 | 9.307 | 0.840 | 1.580 / 2.867 | 9.3 |
| Isolated street baseline | 42.501 | 9.306 | 0.836 | 1.580 / 2.868 | 8.5 |
| Friction 0.5 | 42.312 | 9.209 | 0.788 | 1.708 / 2.873 | 1.2 |
| Friction 0.3 | 42.269 | 9.200 | 0.821 | 1.730 / 2.874 | 1.0 |
| IMU seed 42 | 42.492 | 9.303 | 0.828 | 1.391 / 3.064 | 9.7 |
| Delay 9 ms | 42.501 | 9.296 | 0.838 | 1.580 / 2.867 | 7.9 |
| Extra resistance 1.5 N at axle | 42.179 | 9.324 | 0.630 | 0.156 / 4.284 | 1.5 |
| Base mass centre raised 10 mm | 42.547 | 9.336 | 0.831 | 1.547 / 2.702 | 11.7 |
| 4 kg at −120 mm | 42.534 | 9.422 | 0.784 | 0.858 / 2.647 | 8.9 |
| 2 kg at +240 mm | 42.695 | 9.483 | 0.872 | 1.093 / 2.200 | **24.2 fail** |
| 4 kg at +240 mm | 42.904 | 9.699 | 0.738 | 0.431 / 1.384 | **36.5 fail** |
| Governor, campus | 37.923 | 8.198 | 1.923 | 1.859 / 2.479 | 7.6 |
| Governor, isolated street | 37.827 | 8.203 | 1.914 | 1.859 / 2.481 | 1.8 |
| Governor, friction 0.5, 9 ms, seed 42 | 37.707 | 8.116 | 2.120 | 1.669 / 2.649 | 4.0 |
| Governor, friction 0.5, 9 ms, seed 7 | 37.714 | 8.109 | 1.922 | 1.867 / 2.444 | 2.3 |
| Governor, extra 1.5 N at axle | 37.560 | 8.223 | 2.174 | 0.359 / 3.894 | 1.1 |
| Governor, 4 kg at +240 mm | — | — | 2.355 | −0.384 / — | **arm guard** |

The standard setup uses seed 1 and 5 ms delay. Seeds 1, 42 and 7 give static pitch biases +0.277°, −0.288° and +0.300°. A different seed also changes noise. The peak pitch estimation error reaches 0.357° on the seed 7 governor trial. The 0.35° base allowance alone would not cover that. The rate allowance is a design estimate. In two further `sensitivity.py` trials, low and high tread models, each known to its regulator, gave 9.197 and 9.204 m braking at friction 0.5 and 9 ms delay. Both retained at least 109 N on each tyre and 283 mm under the rollers.

On the complete campus, the governor cut the path by 10.8% and braking displacement by 11.9%. Speed averaged 2.007 m/s in cruise. Peak estimated pitch was 1.859°, with a peak estimation error of 0.302°. The lighter tyre carried at least 112.48 N. Minimum tip clearance was 313 mm. The robot still reversed 93 mm during settling. After the brake command at 31.634 s, the last interval reaching 0.02 m/s ended at 44.994 s. This took 13.36 s, similar to the recorded 13.29 s. A shorter braking distance does not justify a shorter hold in the shot. Removing distant scenery changed settling substantially for the governor. Judge timing on the full scene.

An extra 1.5 N resisting motion through the axle left just 0.156 N of drive reserve for the baseline and 0.359 N for the governor. With that resistance the governor reached a minimum joint angle of 1.188 rad. With 4 kg at +240 mm the governor lost its steady reserve. The arm guard stopped the test at 16.174 s with one angle at 1.149864 rad and speed at 0.883 m/s. The baseline with 2 kg or 4 kg at that height missed the final 20 mm/s criterion, despite positive steady reserves. Weight and its height both matter.

**Keep the filmed controller and the unloaded, level route.** The faster profile traded some brake reserve and pitch margin for distance while improving launch reserve. Neither driver detects payload or estimates changing surface resistance. These selected simulations give no population failure rate, disturbance guarantee or hardware validation. The governor needs separate qualification and a new take before film use.

## Staging the rolling and recovery controllers for film review

Run these commands from the repository root with the simulation environment above. Here `run` is the complete rolling take. Generate `out100` with the [recovery instructions](getup.md) in this checkout. The recovery manifest includes `filmspec.py`, so the older recovery recording needs a fresh simulation after the film gate changes. Keep both source directories intact.

```sh
tool=mk3/demo/film/tools/guided.py
python "$tool" prepare rolling run stage/roll
python "$tool" prepare getup out100 stage/rise
python "$tool" check rolling stage/roll
python "$tool" check getup stage/rise
python "$tool" audit rolling stage/roll
python "$tool" audit getup stage/rise
GUIDED_ROLLING=stage/roll GUIDED_GETUP=stage/rise python mk3/demo/film/test_guided.py -v
python mk3/demo/film/test_loads.py -v
python mk3/demo/film/test_preflight.py -v
```

Each preparation copies only the exact expected snapshot and raw files to temporary storage. A separate Python process audits the packets, dynamics, electrical model, contacts and shot. It must regenerate every command with zero error. The tool creates a new destination only after verification. It leaves the original measurements and any existing audit untouched. Keep the two paths under each destination together. Both are relative to `mk3`.

| Take | Controller tree | Untouched Recorder file | Storyboard selection on campus |
| --- | --- | --- | --- |
| Rolling | `autonomy/tools/rolling/` | `demo/rec/rolling.json` | `"controller": "rolling", "rec": "rolling"` |
| Recovery | `autonomy/tools/getup/` | `demo/rec/getup.json` | `"controller": "getup", "rec": "getup"` |

Neither moving shot accepts a separate `driver`, posed display or replacement recording. These releases require explicit review and installation. The preparation tool leaves the active release folders, recordings, scenes and storyboard alone. For an installed release, pass `mk3` as the root to `check` or `audit`.

Inside each controller tree, `proof/` holds the packet archives, original measurement index, fresh audit and `replay.json` with SHA-256 fingerprints of the recording, code and evidence. The checks bind files to the reviewed release. They provide no independent signature of its author. `check` verifies the receipt, active sources and compiled candidate. `audit` additionally repeats the complete packet replay on a temporary copy. Its CPU timings will vary. The receipt is bound to the audit that produced it.

The rolling controller has exactly five Python modules, `arms`, `estimator`, `free_roll`, `wbc` and `rolling_driver`. All five must match both the Recorder and the active sources. The arm lookup, simulation, specification, scene dependencies, C7 electrical model, harness and raw archive must match as well. The 500 Hz replay covers 26,000 commands, including 24,000 free-control ticks. Recovery uses its C7-derived manifest and 13 imported controller modules including `lowlevel`. C7's unused `estimator.py` remains in the snapshot. Recovery requires 1,500 survey and 4,000 recovery commands, accepted registration and clearance for both postures.

The fit gate reads the release receipt after the existing frozen CAD, scene, loads, physical contacts, claims, edge, tyre and mass checks. The rolling exception to the `lowlevel.py` requirement applies only to its complete verified file set. All other moving controllers retain their previous driver requirements. The integration tests substitute the freeze result only inside the test process to exercise the later gates. The actual release still needs a frozen robot, confirmed scenes and the normal film verification, including joints and cameras.

### Moving to a revalidated CAD table

First compare the new build and revalidate the embedded simulation table. For a table-only change, supply the old model from a previously verified snapshot. The following prints a proposed patch for review. It rejects edits outside the literal `MASS` value, unknown old hashes and unchanged models.

```sh
python mk3/demo/film/tools/guided.py repin stage/roll/autonomy/tools/rolling/sim/model.py > guided-pins.patch
git apply --check guided-pins.patch
```

Review the table and both updated pins before applying the patch. This command makes no release decision. Rebuild both takes with fresh output directories after a model change, then rerun the audits, sensitivity, geometry and film checks. No external mass override or modification of an existing recording can substitute for this.

## Optional terminal brake for a high payload

The original unloaded take and its release inputs are unchanged. `loaded.py` selects a wrapper only for the straight single-stop diagnostic. It never receives simulated speed, payload or pose. It infers forward speed from R times the sum of mean shaft speed and measured pitch rate. During the constant −0.28 m/s² phase above 0.4 m/s, it averages the excess over the reference. If that average exceeds 20 mm/s it enables the correction for this stop. This residual includes sensor lag, slip and radius error. It cannot determine cargo mass.

Near rest the distance integrator can command significant reverse motion to recover a tracking error. With commanded speed v, use w = clip(1 − v/0.4, 0, 1). Multiply accumulated error by exp(−0.8 w Δt) before the ordinary integral update. Remove the fraction w² of the regulator's wheel friction compensation. Actual friction and all plant and safety limits stay in force. At 4 kg the original, integral-only and friction-only trials reached 36.47, 19.77 and 32.53 mm/s respectively in the final second. The combination reached 4.79 mm/s.

With a plateau B and linear shoulders of duration T, the ideal stop from V takes V/B + T seconds and covers V(V/B + T)/2. At 0.4 m/s, 2.43 s remain. The remaining reference distance is v²/(2B) + BT²/24. The wrapper adds the wheel odometry since negative acceleration began and an estimate of the remaining tracking error, the mean excess speed times v/B + T/2. This is a point forecast. On the recorded empty campus packets it predicted 9.216 m against 9.307 m observed. It cannot provide a guaranteed stopping distance. In an idealized sampled linearization of pitch and forward speed, the slowest decay rate across three tested loads, 6 and 10 ms sensor ages and two assumed drag slopes changed from 0.065/s to 0.617/s. The model omits stick-slip and time-varying trim. Retain the nonlinear checks.

```sh
p=mk3/bench/rolling
python "$p/test_loaded.py" -v
python "$p/loaded.py" replay run
python "$p/loaded.py" study braking heavy half nominal heavy42 half42 heavy7 half7
```

All seven independently initialized cases completed 26,000 steps on isolated campus asphalt. The source log `road11status.log` has SHA-256 `adbbda82639f04c3dec46c5c7c7471627ba6f851d307a89b57982ea6ce8e64b6`. The table uses maximum planar speed in the final second. Cruise is mean longitudinal speed. The split-limit reserve remains a steady estimate. Half and heavy carry 2 and 4 kg respectively, centred 240 mm above the axle. Unsuffixed cases use seed 1, tyre friction 0.9 and 5 ms delay. Suffixes 42 and 7 change the seed, reduce friction to 0.5 and increase configured delay to 9 ms.

| Case | Cruise, m/s | Brake, m | Reverse, mm | Hold, mm/s | Pitch peak, ° | Min arm, rad | Drive reserve, N |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| nominal | 2.006 | 9.306 | 94.6 | 8.47 | 0.836 | 1.312 | 1.580 |
| half | 2.015 | 9.493 | 24.9 | 6.50 | 0.856 | 1.250 | 1.093 |
| heavy | 2.027 | 9.717 | 19.9 | 4.79 | 0.708 | 1.169 | 0.431 |
| half42 | 2.020 | 9.373 | 26.9 | 4.18 | 1.008 | 1.256 | 1.075 |
| heavy42 | 2.029 | 9.596 | 20.1 | 6.23 | 1.080 | 1.208 | 0.554 |
| half7 | 2.020 | 9.382 | 15.8 | 3.89 | 0.540 | 1.257 | 1.130 |
| heavy7 | 2.029 | 9.592 | 12.4 | 6.16 | 0.691 | 1.198 | 0.436 |

The empty campus replay reproduced every command exactly and never enabled the correction. In paired local runs, the correction added 10 and 17 mm of forward excursion at 2 and 4 kg. Launch still has only 19 mrad of arm margin and 0.431 N of estimated reserve at 4 kg. The payload bodies have no collision geometry. These seven trials do not qualify hardware, slopes, unknown loads or emergency braking. Keep the shot unloaded.

## Proposed 35 mm tracking shot

This alternative camera keeps the unloaded recording, time window, captions and claims from `shot.json`. Use a fresh plan name with `--make-plan`. Omit the flag to check an existing single-shot plan. Set `BPY` to Python with Blender 5 and `CAMPUS` to the pinned campus blend file. Run the visibility check in its own process. It opens the scene without saving or rendering.

```sh
p=mk3/bench/rolling
python "$p/test_cinema.py" -v
python "$p/cinema.py" run proposed.json review --make-plan
"$BPY" "$p/campus_sight.py" "$CAMPUS" review/rays.npz review/sight.json
```

Use `review/insert.json` as one storyboard shot. `baked.json` contains frame-centre cameras. `composition.csv` includes the centre, exposure limits at ±0.15 frames and inspection samples at ±0.25 frames. The 16 s shot starts at recorder time 33.5 s, runs at normal speed and shows the brake command at frame 36. A front three-quarter view moves through a side view to a rear three-quarter view as the robot stops. The orbit closes from 2.38 to 2.08 m. The elevation rises from 5° to 15°. The initial 614 px of space on the right leaves room in the direction of travel.

For the proposal with SHA-256 `fc491e92758dad95cb9a633e882b6b3aa81b79031cae5be1cc8b00f9670aea34`, the analysis used the recording `08393c1a72b5`, guided GLB `a4467415e009` and campus `5b304bad76e7`. The table gives pixel sizes at 1920 × 1080 and 24 fps.

| Measurement | Result |
| --- | --- |
| CAD silhouette, width and height | 756–907 px and 571–651 px |
| Minimum free space, left, top, right, bottom | 386.7, 148.7, 540.7, 279.8 px |
| Least projected gap between tip groups and tyres | 92.65 px |
| Peak 1/80 s travel of hull vertices, base and mast | 0.425 and 0.303 px |
| Peak travel, arms including tips and spinning wheels | 2.113 and 21.805 px |
| Worst estimated thin-lens defocus at f/7.1 | 0.928 px |
| Camera height, peak speed and acceleration | 0.567–0.916 m, 2.003 m/s and 0.351 m/s² |
| Maximum camera angular speed | 5.363°/s |
| Clearance of the viewing volume to simulated obstacles | 1.567 m |

Camera and body transforms follow the film's half-frame and quarter-frame keys with linear quaternion channels, matched signs and normalization. Lens and focus hold for each frame. The shutter estimate sums the largest projected displacement of the same vertex over each half exposure for each rigid group. It allows visible wheel rotation while keeping the housing sharp. The thin-lens estimate uses axial distances on the 36 mm sensor. These estimates omit material response, tyre deformation and reconstruction filters. The 200 px caption reserve and 540 px minimum subject height are additional composition checks.

Blender 5.0.1 inspected 59,507 evaluated scene instances. Five intersected the bounding box of the rays and road checks, giving 526,071 triangles. None of the 32,640 sight lines was obstructed. Each of 1,920 poses targets nine rigid hull centroids and eight outline extrema shifted 7% toward the axle. Direct scene queries agreed on 51 sight lines and three downward checks on the street. Neither restricted area projected into the expanded frame.

These samples cover the static campus only. They do not prove every pixel visible, account for self-occlusion or cover moving leaves. Keep the final scene, leaves, camera, contact and joint checks, including `verify.py -- rolling --every 1` after integration. Regenerate both reports on any geometry, motion, scene or camera change. This tool neither modifies the storyboard nor approves a release.
